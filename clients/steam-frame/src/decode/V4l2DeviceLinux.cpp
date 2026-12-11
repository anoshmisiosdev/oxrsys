// SPDX-License-Identifier: MPL-2.0

#include "V4l2Device.h"

#include <dirent.h>
#include <fcntl.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <cstdlib>
#include <cstring>

namespace oxr::frame
{
namespace
{
class LinuxV4l2Device final : public V4l2Device
{
public:
    LinuxV4l2Device(int fd, std::string path) : fd_(fd), path_(std::move(path)) {}
    ~LinuxV4l2Device() override
    {
        if (fd_ >= 0)
        {
            ::close(fd_);
        }
    }

    int Ioctl(unsigned long request, void* arg) override
    {
        for (;;)
        {
            if (::ioctl(fd_, request, arg) == 0)
            {
                return 0;
            }
            if (errno != EINTR)
            {
                return -errno;
            }
        }
    }

    void* Map(size_t length, off_t offset) override
    {
        void* address = ::mmap(nullptr, length, PROT_READ | PROT_WRITE, MAP_SHARED, fd_, offset);
        return address == MAP_FAILED ? nullptr : address;
    }

    void Unmap(void* address, size_t length) override { ::munmap(address, length); }

    int Poll(short events, int timeoutMs, short* revents) override
    {
        pollfd descriptor{};
        descriptor.fd = fd_;
        descriptor.events = events;
        const int result = ::poll(&descriptor, 1, timeoutMs);
        if (result < 0)
        {
            return -errno;
        }
        *revents = descriptor.revents;
        return result;
    }

    const std::string& Path() const override { return path_; }

private:
    int fd_;
    std::string path_;
};

// "video12" -> 12, anything else -> -1
long VideoNodeNumber(const char* name, const char* prefix)
{
    const size_t prefixLength = std::strlen(prefix);
    if (std::strncmp(name, prefix, prefixLength) != 0 || name[prefixLength] == 0)
    {
        return -1;
    }
    char* end = nullptr;
    const long value = std::strtol(name + prefixLength, &end, 10);
    return (end && *end == 0 && value >= 0) ? value : -1;
}
} // namespace

std::unique_ptr<V4l2Device> OpenV4l2DeviceNode(const std::string& path)
{
    const int fd = ::open(path.c_str(), O_RDWR | O_NONBLOCK | O_CLOEXEC);
    if (fd < 0)
    {
        return nullptr;
    }
    return std::make_unique<LinuxV4l2Device>(fd, path);
}

std::vector<std::string> ListV4l2CandidateNodes()
{
    std::vector<std::pair<long, std::string>> decoderNodes;
    std::vector<std::pair<long, std::string>> videoNodes;
    if (DIR* directory = ::opendir("/dev"))
    {
        while (const dirent* entry = ::readdir(directory))
        {
            long number = VideoNodeNumber(entry->d_name, "video-dec");
            if (number >= 0)
            {
                decoderNodes.emplace_back(number, std::string("/dev/") + entry->d_name);
                continue;
            }
            number = VideoNodeNumber(entry->d_name, "video");
            if (number >= 0 && number < 256)
            {
                videoNodes.emplace_back(number, std::string("/dev/") + entry->d_name);
            }
        }
        ::closedir(directory);
    }
    std::sort(decoderNodes.begin(), decoderNodes.end());
    std::sort(videoNodes.begin(), videoNodes.end());
    std::vector<std::string> result;
    for (auto& node : decoderNodes)
    {
        result.push_back(std::move(node.second));
    }
    for (auto& node : videoNodes)
    {
        result.push_back(std::move(node.second));
    }
    return result;
}

} // namespace oxr::frame
