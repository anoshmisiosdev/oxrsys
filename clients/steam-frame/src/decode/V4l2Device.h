// SPDX-License-Identifier: MPL-2.0
//
// Thin seam over a V4L2 memory-to-memory device node so the stateful decoder logic can be driven by
// a simulated device in tests. The real implementation wraps an fd from /dev/video*.

#pragma once

#include <sys/types.h>

#include <cstddef>
#include <functional>
#include <memory>
#include <string>
#include <vector>

namespace oxr::frame
{

class V4l2Device
{
public:
    virtual ~V4l2Device() = default;

    // Returns 0 on success, otherwise -errno (never sets/reads errno for the caller).
    virtual int Ioctl(unsigned long request, void* arg) = 0;

    // mmap a buffer plane (offset comes from VIDIOC_QUERYBUF). nullptr on failure.
    virtual void* Map(size_t length, off_t offset) = 0;
    virtual void Unmap(void* address, size_t length) = 0;

    // poll(2) on the node. Returns >0 when revents is set, 0 on timeout, -errno on failure.
    virtual int Poll(short events, int timeoutMs, short* revents) = 0;

    // Human readable node path, for logs.
    virtual const std::string& Path() const = 0;
};

using V4l2DeviceOpener = std::function<std::unique_ptr<V4l2Device>(const std::string& path)>;

// Opens a real device node (O_RDWR | O_NONBLOCK | O_CLOEXEC). nullptr when it cannot be opened.
std::unique_ptr<V4l2Device> OpenV4l2DeviceNode(const std::string& path);

// Candidate decoder nodes in probe order: /dev/video-dec*, then /dev/video0..127 (only ones that exist).
std::vector<std::string> ListV4l2CandidateNodes();

} // namespace oxr::frame
