// SPDX-License-Identifier: MPL-2.0

#include "PacketReceiver.h"

#include <fcntl.h>
#include <netinet/in.h>
#include <poll.h>
#include <pthread.h>
#include <sched.h>
#include <sys/resource.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <cstring>

#if defined(__linux__)
#include <sys/syscall.h>
#endif

#include "Log.h"

namespace oxr::frame
{
namespace
{
bool MakePipe(int fds[2])
{
    if (::pipe(fds) != 0)
    {
        return false;
    }
    for (int i = 0; i < 2; ++i)
    {
        ::fcntl(fds[i], F_SETFL, ::fcntl(fds[i], F_GETFL, 0) | O_NONBLOCK);
        ::fcntl(fds[i], F_SETFD, FD_CLOEXEC);
    }
    return true;
}

void ClosePipe(int fds[2])
{
    for (int i = 0; i < 2; ++i)
    {
        if (fds[i] >= 0)
        {
            ::close(fds[i]);
            fds[i] = -1;
        }
    }
}

void DrainPipe(int fd)
{
    char sink[64];
    while (::read(fd, sink, sizeof(sink)) > 0)
    {
    }
}

// Best effort: a real-time slot if the system allows it, else a higher nice level, else nothing.
void RaisePriority()
{
    sched_param param{};
    param.sched_priority = std::min(10, sched_get_priority_max(SCHED_FIFO));
    if (pthread_setschedparam(pthread_self(), SCHED_FIFO, &param) == 0)
    {
        OXRF_LOGI("video receive thread: real-time priority");
        return;
    }
#if defined(__linux__)
    const auto tid = static_cast<id_t>(::syscall(SYS_gettid));
    if (::setpriority(PRIO_PROCESS, tid, -10) == 0)
    {
        OXRF_LOGI("video receive thread: nice -10");
        return;
    }
#endif
    OXRF_LOGI("video receive thread: normal priority (no permission to raise it)");
}
} // namespace

PacketReceiver::PacketReceiver(int fd, size_t capacity) : fd_(fd), capacity_(std::max<size_t>(capacity, 16))
{
    slots_.resize(capacity_ * kSlotSize);
    sizes_.resize(capacity_);
    sources_.resize(capacity_);
}

PacketReceiver::~PacketReceiver() { Stop(); }

bool PacketReceiver::Start()
{
    if (running_ || fd_ < 0 || !MakePipe(stop_) || !MakePipe(wake_))
    {
        ClosePipe(stop_);
        ClosePipe(wake_);
        return false;
    }
#if defined(__linux__) && defined(SO_RXQ_OVFL)
    const int one = 1;
    ::setsockopt(fd_, SOL_SOCKET, SO_RXQ_OVFL, &one, sizeof(one));
#endif
    running_ = true;
    thread_ = std::thread([this] { Run(); });
    return true;
}

void PacketReceiver::Stop()
{
    if (running_.exchange(false))
    {
        const char byte = 1;
        (void)!::write(stop_[1], &byte, 1);
    }
    if (thread_.joinable())
    {
        thread_.join();
    }
    ClosePipe(stop_);
    ClosePipe(wake_);
}

void PacketReceiver::Signal()
{
    // mutex_ held
    if (!signaled_)
    {
        signaled_ = true;
        const char byte = 1;
        (void)!::write(wake_[1], &byte, 1);
    }
}

void PacketReceiver::Push(const uint8_t* data, size_t size, uint32_t source)
{
    // mutex_ held
    ++stats_.received;
    if (size > kSlotSize)
    {
        ++stats_.oversized;
        return;
    }
    if (count_ == capacity_)
    {
        head_ = (head_ + 1) % capacity_; // keep the newest: old video is useless anyway
        --count_;
        ++stats_.queueDrops;
    }
    const size_t slot = (head_ + count_) % capacity_;
    std::memcpy(&slots_[slot * kSlotSize], data, size);
    sizes_[slot] = static_cast<uint32_t>(size);
    sources_[slot] = source;
    ++count_;
    stats_.maxQueued = std::max(stats_.maxQueued, count_);
}

size_t PacketReceiver::Take(Batch& out, size_t max)
{
    std::lock_guard<std::mutex> lock(mutex_);
    const size_t n = std::min(max, count_);
    for (size_t i = 0; i < n; ++i)
    {
        const size_t slot = head_;
        const uint8_t* begin = &slots_[slot * kSlotSize];
        out.data.insert(out.data.end(), begin, begin + sizes_[slot]);
        out.sizes.push_back(sizes_[slot]);
        out.sources.push_back(sources_[slot]);
        head_ = (head_ + 1) % capacity_;
        --count_;
    }
    if (count_ == 0 && signaled_)
    {
        signaled_ = false;
        DrainPipe(wake_[0]);
    }
    return n;
}

PacketReceiver::Stats PacketReceiver::GetStats() const
{
    std::lock_guard<std::mutex> lock(mutex_);
    return stats_;
}

void PacketReceiver::Run()
{
    RaisePriority();
    constexpr int kBatch = 64;
    std::vector<uint8_t> buffers(static_cast<size_t>(kBatch) * kSlotSize);
#if defined(__linux__)
    std::vector<mmsghdr> messages(kBatch);
    std::vector<iovec> vectors(kBatch);
    std::vector<sockaddr_in> addresses(kBatch);
    constexpr size_t kControlSize = CMSG_SPACE(sizeof(uint32_t));
    std::vector<uint8_t> controls(static_cast<size_t>(kBatch) * kControlSize);
#endif
    pollfd descriptors[2] = {{fd_, POLLIN, 0}, {stop_[0], POLLIN, 0}};
    while (running_)
    {
        descriptors[0].revents = descriptors[1].revents = 0;
        const int ready = ::poll(descriptors, 2, 200);
        if (ready < 0 && errno != EINTR)
        {
            OXRF_LOGW("video receive thread: poll failed: %s", std::strerror(errno));
            break;
        }
        if (!running_ || (descriptors[1].revents & POLLIN))
        {
            break;
        }
        if (!(descriptors[0].revents & POLLIN))
        {
            continue;
        }
        for (;;) // read until the socket is empty
        {
#if defined(__linux__)
            for (int i = 0; i < kBatch; ++i)
            {
                vectors[i] = iovec{&buffers[static_cast<size_t>(i) * kSlotSize], kSlotSize};
                messages[i] = mmsghdr{};
                messages[i].msg_hdr.msg_iov = &vectors[i];
                messages[i].msg_hdr.msg_iovlen = 1;
                messages[i].msg_hdr.msg_name = &addresses[i];
                messages[i].msg_hdr.msg_namelen = sizeof(sockaddr_in);
                messages[i].msg_hdr.msg_control = &controls[static_cast<size_t>(i) * kControlSize];
                messages[i].msg_hdr.msg_controllen = kControlSize;
            }
            const int got = ::recvmmsg(fd_, messages.data(), kBatch, MSG_DONTWAIT, nullptr);
            if (got <= 0)
            {
                break;
            }
            std::lock_guard<std::mutex> lock(mutex_);
            for (int i = 0; i < got; ++i)
            {
                msghdr& header = messages[i].msg_hdr;
                for (cmsghdr* c = CMSG_FIRSTHDR(&header); c; c = CMSG_NXTHDR(&header, c))
                {
#ifdef SO_RXQ_OVFL
                    if (c->cmsg_level == SOL_SOCKET && c->cmsg_type == SO_RXQ_OVFL)
                    {
                        uint32_t counter = 0;
                        std::memcpy(&counter, CMSG_DATA(c), sizeof(counter));
                        if (haveKernelDropCounter_)
                        {
                            stats_.kernelDrops += counter - lastKernelDropCounter_;
                        }
                        else
                        {
                            stats_.kernelDrops += counter; // drops before the first read count too
                        }
                        lastKernelDropCounter_ = counter;
                        haveKernelDropCounter_ = true;
                    }
#endif
                }
                const size_t size = (header.msg_flags & MSG_TRUNC) ? kSlotSize + 1 : messages[i].msg_len;
                Push(&buffers[static_cast<size_t>(i) * kSlotSize], size, addresses[i].sin_addr.s_addr);
            }
            Signal();
            if (got < kBatch)
            {
                break;
            }
#else
            int got = 0;
            std::unique_lock<std::mutex> lock(mutex_, std::defer_lock);
            for (; got < kBatch; ++got)
            {
                sockaddr_in address{};
                socklen_t length = sizeof(address);
                uint8_t* buffer = &buffers[static_cast<size_t>(got) * kSlotSize];
                const ssize_t n = ::recvfrom(fd_, buffer, kSlotSize, MSG_DONTWAIT | MSG_TRUNC,
                                             reinterpret_cast<sockaddr*>(&address), &length);
                if (n < 0)
                {
                    break;
                }
                if (!lock.owns_lock())
                {
                    lock.lock();
                }
                Push(buffer, static_cast<size_t>(n), address.sin_addr.s_addr);
            }
            if (lock.owns_lock())
            {
                Signal();
            }
            if (got < kBatch)
            {
                break;
            }
#endif
        }
    }
}

} // namespace oxr::frame
