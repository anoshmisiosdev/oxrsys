// SPDX-License-Identifier: MPL-2.0
//
// Drains one UDP socket on its own high-priority thread into a large userspace queue, so a small
// kernel receive buffer (Linux defaults to ~208 KiB) never overflows on keyframe bursts while the
// session thread is busy. On Linux it reads up to 64 datagrams per system call (recvmmsg) and
// reports the kernel's own drop counter (SO_RXQ_OVFL).

#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <mutex>
#include <thread>
#include <vector>

namespace oxr::frame
{

class PacketReceiver
{
public:
    static constexpr size_t kSlotSize = 2048;       // larger datagrams are dropped (video uses <= 1424)
    static constexpr size_t kDefaultCapacity = 8192; // ~2 s of a 40 Mbps stream

    // Packets taken out by Take(): `data` holds them back to back.
    struct Batch
    {
        std::vector<uint8_t> data;
        std::vector<uint32_t> sizes;
        std::vector<uint32_t> sources; // network byte order
        void Clear()
        {
            data.clear();
            sizes.clear();
            sources.clear();
        }
    };

    struct Stats
    {
        uint64_t received = 0;     // datagrams read from the socket
        uint64_t queueDrops = 0;   // oldest datagrams dropped because the queue was full
        uint64_t oversized = 0;    // datagrams larger than kSlotSize
        uint64_t kernelDrops = 0;  // datagrams the kernel dropped before we read them (Linux)
        size_t maxQueued = 0;      // high-water mark of the queue
    };

    // Does not own `fd`; Stop() (or the destructor) must run before the socket is closed.
    explicit PacketReceiver(int fd, size_t capacity = kDefaultCapacity);
    ~PacketReceiver();
    PacketReceiver(const PacketReceiver&) = delete;
    PacketReceiver& operator=(const PacketReceiver&) = delete;

    bool Start();
    void Stop();

    // Readable while packets are queued; poll it instead of the socket.
    int WakeFd() const { return wake_[0]; }

    // Appends up to `max` queued packets to `out` (oldest first). Returns how many.
    size_t Take(Batch& out, size_t max);

    Stats GetStats() const;

private:
    void Run();
    void Push(const uint8_t* data, size_t size, uint32_t source);
    void Signal();

    int fd_;
    int stop_[2] = {-1, -1};
    int wake_[2] = {-1, -1};
    std::thread thread_;
    std::atomic<bool> running_{false};

    mutable std::mutex mutex_;
    std::vector<uint8_t> slots_;
    std::vector<uint32_t> sizes_;
    std::vector<uint32_t> sources_;
    size_t capacity_;
    size_t head_ = 0; // oldest
    size_t count_ = 0;
    bool signaled_ = false;
    Stats stats_;
#if defined(__linux__)
    uint32_t lastKernelDropCounter_ = 0;
    bool haveKernelDropCounter_ = false;
#endif
};

} // namespace oxr::frame
