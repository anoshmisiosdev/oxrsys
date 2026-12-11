// SPDX-License-Identifier: MPL-2.0

#include "FakeV4l2Device.h"

#include <fcntl.h>
#include <poll.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <cstdlib>
#include <cstring>

namespace oxr::frame::test
{

FakeV4l2Device::FakeV4l2Device(FakeV4l2Config config, std::string path)
    : config_(std::move(config)), path_(std::move(path))
{
    captureFormat_ = config_.defaultCaptureFormat;
}

FakeV4l2Device::~FakeV4l2Device()
{
    for (auto& [offset, mapping] : mappings_)
    {
        violations.push_back("buffer still mapped at destruction (offset " +
                             std::to_string(offset) + ")");
        std::free(mapping.first);
    }
}

void FakeV4l2Device::Violation(const std::string& what) { violations.push_back(what); }

void FakeV4l2Device::FailIoctl(unsigned long request, int error, int times)
{
    failures_[request] = {error, times};
}

size_t FakeV4l2Device::OpenExportedFds() const
{
    return static_cast<size_t>(std::count_if(exportedFds_.begin(), exportedFds_.end(),
                                             [](int fd) { return ::fcntl(fd, F_GETFD) != -1; }));
}

uint32_t FakeV4l2Device::outputQueued() const
{
    return static_cast<uint32_t>(
        std::count_if(output_.begin(), output_.end(), [](const Buffer& b) { return b.queued; }));
}

uint32_t FakeV4l2Device::captureQueued() const
{
    return static_cast<uint32_t>(
        std::count_if(capture_.begin(), capture_.end(), [](const Buffer& b) { return b.queued; }));
}

uint32_t FakeV4l2Device::CapturePlanes() const
{
    return captureFormat_ == V4L2_PIX_FMT_NV12M ? 2u : 1u;
}

uint32_t FakeV4l2Device::Pitch() const
{
    const uint32_t a = std::max<uint32_t>(1, config_.pitchAlignment);
    return (config_.codedWidth + a - 1) / a * a;
}

void FakeV4l2Device::FillCaptureFormat(v4l2_pix_format_mplane* pix) const
{
    pix->pixelformat = captureFormat_;
    pix->width = config_.codedWidth;
    pix->height = config_.codedHeight;
    pix->field = V4L2_FIELD_NONE;
    const uint32_t pitch = Pitch();
    if (captureFormat_ == V4L2_PIX_FMT_NV12M)
    {
        pix->num_planes = 2;
        pix->plane_fmt[0].bytesperline = pitch;
        pix->plane_fmt[0].sizeimage = pitch * config_.codedHeight;
        pix->plane_fmt[1].bytesperline = pitch;
        pix->plane_fmt[1].sizeimage = pitch * config_.codedHeight / 2;
    }
    else
    {
        pix->num_planes = 1;
        pix->plane_fmt[0].bytesperline = pitch;
        pix->plane_fmt[0].sizeimage = pitch * config_.codedHeight * 3 / 2;
    }
}

int FakeV4l2Device::Ioctl(unsigned long request, void* arg)
{
    auto failure = failures_.find(request);
    if (failure != failures_.end() && failure->second.second != 0)
    {
        if (failure->second.second > 0)
        {
            --failure->second.second;
        }
        return -failure->second.first;
    }
    if (!arg)
    {
        Violation("ioctl with null argument");
        return -EFAULT;
    }
    switch (request)
    {
    case VIDIOC_QUERYCAP:
        return QueryCap(static_cast<v4l2_capability*>(arg));
    case VIDIOC_ENUM_FMT:
        return EnumFmt(static_cast<v4l2_fmtdesc*>(arg));
    case VIDIOC_G_FMT:
        return GFmt(static_cast<v4l2_format*>(arg));
    case VIDIOC_S_FMT:
        return SFmt(static_cast<v4l2_format*>(arg));
    case VIDIOC_REQBUFS:
        return Reqbufs(static_cast<v4l2_requestbuffers*>(arg));
    case VIDIOC_QUERYBUF:
        return Querybuf(static_cast<v4l2_buffer*>(arg));
    case VIDIOC_QBUF:
        return Qbuf(static_cast<v4l2_buffer*>(arg));
    case VIDIOC_DQBUF:
        return Dqbuf(static_cast<v4l2_buffer*>(arg));
    case VIDIOC_STREAMON:
        return Streamon(*static_cast<int*>(arg), true);
    case VIDIOC_STREAMOFF:
        return Streamon(*static_cast<int*>(arg), false);
    case VIDIOC_SUBSCRIBE_EVENT:
    {
        const auto* subscription = static_cast<v4l2_event_subscription*>(arg);
        if (subscription->type == V4L2_EVENT_SOURCE_CHANGE)
        {
            sourceChangeSubscribed_ = true;
            return 0;
        }
        return subscription->type == V4L2_EVENT_EOS ? 0 : -EINVAL;
    }
    case VIDIOC_DQEVENT:
        return Dqevent(static_cast<v4l2_event*>(arg));
    case VIDIOC_G_SELECTION:
        return GSelection(static_cast<v4l2_selection*>(arg));
    case VIDIOC_G_CTRL:
        return GCtrl(static_cast<v4l2_control*>(arg));
    case VIDIOC_EXPBUF:
        return Expbuf(static_cast<v4l2_exportbuffer*>(arg));
    default:
        return -ENOTTY;
    }
}

int FakeV4l2Device::QueryCap(v4l2_capability* caps)
{
    std::memset(caps, 0, sizeof(*caps));
    std::strncpy(reinterpret_cast<char*>(caps->driver), config_.driver.c_str(),
                 sizeof(caps->driver) - 1);
    std::strncpy(reinterpret_cast<char*>(caps->card), "Fake decoder", sizeof(caps->card) - 1);
    caps->device_caps = config_.deviceCaps;
    caps->capabilities = config_.deviceCaps | V4L2_CAP_DEVICE_CAPS;
    return 0;
}

int FakeV4l2Device::EnumFmt(v4l2_fmtdesc* desc)
{
    const std::vector<uint32_t>* list = nullptr;
    if (desc->type == V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE)
    {
        list = &config_.outputFormats;
    }
    else if (desc->type == V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE)
    {
        list = &config_.captureFormats;
    }
    if (!list || desc->index >= list->size())
    {
        return -EINVAL;
    }
    desc->pixelformat = (*list)[desc->index];
    return 0;
}

int FakeV4l2Device::GFmt(v4l2_format* format)
{
    if (format->type == V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE)
    {
        if (!headersSeen_)
        {
            return -EINVAL; // the format is unknown until the stream headers are parsed
        }
        FillCaptureFormat(&format->fmt.pix_mp);
        return 0;
    }
    if (format->type == V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE)
    {
        format->fmt.pix_mp.pixelformat = outputFormat_;
        format->fmt.pix_mp.num_planes = 1;
        format->fmt.pix_mp.plane_fmt[0].sizeimage = config_.outputBufferSize;
        return 0;
    }
    return -EINVAL;
}

int FakeV4l2Device::SFmt(v4l2_format* format)
{
    if (format->type == V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE)
    {
        if (!output_.empty())
        {
            return -EBUSY;
        }
        const uint32_t wanted = format->fmt.pix_mp.pixelformat;
        const bool known = std::find(config_.outputFormats.begin(), config_.outputFormats.end(),
                                     wanted) != config_.outputFormats.end();
        outputFormat_ = known ? wanted : config_.outputFormats.front(); // drivers substitute
        format->fmt.pix_mp.pixelformat = outputFormat_;
        format->fmt.pix_mp.num_planes = 1;
        format->fmt.pix_mp.plane_fmt[0].sizeimage = config_.outputBufferSize;
        return 0;
    }
    if (format->type == V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE)
    {
        if (!capture_.empty())
        {
            Violation("S_FMT(CAPTURE) while buffers are allocated");
            return -EBUSY;
        }
        const uint32_t wanted = format->fmt.pix_mp.pixelformat;
        if (std::find(config_.captureFormats.begin(), config_.captureFormats.end(), wanted) !=
            config_.captureFormats.end())
        {
            captureFormat_ = wanted;
        }
        FillCaptureFormat(&format->fmt.pix_mp);
        return 0;
    }
    return -EINVAL;
}

int FakeV4l2Device::Reqbufs(v4l2_requestbuffers* request)
{
    if (request->memory != V4L2_MEMORY_MMAP)
    {
        Violation("REQBUFS with non-MMAP memory");
        return -EINVAL;
    }
    const bool isOutput = request->type == V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
    const bool isCapture = request->type == V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
    if (!isOutput && !isCapture)
    {
        return -EINVAL;
    }
    std::vector<Buffer>& buffers = isOutput ? output_ : capture_;
    const bool streaming = isOutput ? outputStreaming_ : captureStreaming_;
    if (streaming && std::any_of(buffers.begin(), buffers.end(), [](const Buffer& b) { return b.queued; }))
    {
        Violation(std::string("REQBUFS on a streaming ") + (isOutput ? "OUTPUT" : "CAPTURE") +
                  " queue with queued buffers");
        return -EBUSY;
    }
    if (isCapture)
    {
        ++captureReqbufsCalls;
    }
    if (request->count == 0)
    {
        if (isOutput)
        {
            for (auto it = mappings_.begin(); it != mappings_.end();)
            {
                // Mapped memory may outlive REQBUFS(0) in the kernel; the decoder unmaps first.
                ++it;
            }
        }
        buffers.clear();
        if (isCapture)
        {
            doneCapture_.clear();
        }
        return 0;
    }
    if (!buffers.empty())
    {
        Violation("REQBUFS(count>0) without freeing the previous buffers");
        return -EBUSY;
    }
    uint32_t count = request->count;
    if (isOutput)
    {
        count = std::min(count, config_.maxOutputBuffers);
    }
    else
    {
        count = std::max<uint32_t>(count, config_.minBuffersForCapture > 0
                                              ? static_cast<uint32_t>(config_.minBuffersForCapture)
                                              : 1u);
        count = std::min<uint32_t>(count, 32);
    }
    buffers.assign(count, Buffer{});
    request->count = count;
    return 0;
}

int FakeV4l2Device::Querybuf(v4l2_buffer* buffer)
{
    if (!buffer->m.planes)
    {
        Violation("QUERYBUF without a planes array");
        return -EFAULT;
    }
    if (buffer->type == V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE)
    {
        if (buffer->index >= output_.size() || buffer->length < 1)
        {
            return -EINVAL;
        }
        buffer->length = 1;
        buffer->m.planes[0].length = config_.outputBufferSize;
        buffer->m.planes[0].m.mem_offset = buffer->index * 0x1000000u;
        return 0;
    }
    if (buffer->type == V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE)
    {
        const uint32_t planes = CapturePlanes();
        if (buffer->index >= capture_.size() || buffer->length < planes)
        {
            return -EINVAL;
        }
        buffer->length = planes;
        const uint32_t pitch = Pitch();
        if (planes == 2)
        {
            buffer->m.planes[0].length = pitch * config_.codedHeight;
            buffer->m.planes[1].length = pitch * config_.codedHeight / 2;
        }
        else
        {
            buffer->m.planes[0].length = pitch * config_.codedHeight * 3 / 2;
        }
        for (uint32_t i = 0; i < planes; ++i)
        {
            buffer->m.planes[i].data_offset = 0;
            buffer->m.planes[i].m.mem_offset = 0x40000000u + buffer->index * 0x1000000u + i;
        }
        return 0;
    }
    return -EINVAL;
}

void* FakeV4l2Device::Map(size_t length, off_t offset)
{
    if (mappings_.count(offset))
    {
        Violation("buffer mapped twice");
        return nullptr;
    }
    void* memory = std::calloc(1, length);
    mappings_[offset] = {memory, length};
    return memory;
}

void FakeV4l2Device::Unmap(void* address, size_t length)
{
    for (auto it = mappings_.begin(); it != mappings_.end(); ++it)
    {
        if (it->second.first == address)
        {
            if (it->second.second != length)
            {
                Violation("munmap with the wrong length");
            }
            std::free(address);
            mappings_.erase(it);
            return;
        }
    }
    Violation("munmap of an unknown address");
}

int FakeV4l2Device::Qbuf(v4l2_buffer* buffer)
{
    if (buffer->memory != V4L2_MEMORY_MMAP || !buffer->m.planes)
    {
        Violation("QBUF with wrong memory type or no planes");
        return -EINVAL;
    }
    if (buffer->type == V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE)
    {
        if (buffer->index >= output_.size() || buffer->length != 1)
        {
            Violation("QBUF(OUTPUT) bad index or plane count");
            return -EINVAL;
        }
        Buffer& b = output_[buffer->index];
        if (b.queued)
        {
            Violation("QBUF(OUTPUT) of a buffer the driver already owns");
            return -EINVAL;
        }
        if (buffer->m.planes[0].bytesused > config_.outputBufferSize)
        {
            Violation("QBUF(OUTPUT) bytesused larger than the buffer");
            return -EINVAL;
        }
        b.queued = true;
        b.bytesused = buffer->m.planes[0].bytesused;
        b.flags = buffer->flags;
        b.timestamp = buffer->timestamp;
        outputOrder_.push_back(buffer->index);
        Produce();
        return 0;
    }
    if (buffer->type == V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE)
    {
        if (buffer->index >= capture_.size() || buffer->length != CapturePlanes())
        {
            Violation("QBUF(CAPTURE) bad index or plane count");
            return -EINVAL;
        }
        Buffer& b = capture_[buffer->index];
        if (b.queued)
        {
            Violation("QBUF(CAPTURE) of a buffer the driver already owns");
            return -EINVAL;
        }
        b.queued = true;
        b.done = false;
        Produce();
        return 0;
    }
    return -EINVAL;
}

void FakeV4l2Device::Produce()
{
    if (stalled_)
    {
        return;
    }
    // Consume queued bitstream buffers in the order they were queued.
    while (outputStreaming_ && !outputOrder_.empty())
    {
        const uint32_t queuedIndex = outputOrder_.front();
        outputOrder_.pop_front();
        if (queuedIndex >= output_.size())
        {
            continue;
        }
        {
            Buffer& b = output_[queuedIndex];
            if (!b.queued || b.done)
            {
                continue;
            }
            b.done = true;
            if (b.bytesused == 0)
            {
                continue;
            }
            if (!headersSeen_)
            {
                if (config_.requireKeyframeForHeaders && !(b.flags & V4L2_BUF_FLAG_KEYFRAME))
                {
                    continue; // skipped: no sequence headers yet
                }
                headersSeen_ = true;
                if (sourceChangeSubscribed_)
                {
                    v4l2_event event{};
                    event.type = V4L2_EVENT_SOURCE_CHANGE;
                    event.u.src_change.changes = V4L2_EVENT_SRC_CH_RESOLUTION;
                    event.sequence = eventSequence_++;
                    events_.push_back(event);
                }
            }
            decodable_.push_back(b.timestamp);
        }
    }
    // Emit decoded pictures into queued CAPTURE buffers.
    if (!captureStreaming_ || lastDequeued_ || awaitingReconfigure_)
    {
        return;
    }
    for (uint32_t index = 0; index < capture_.size(); ++index)
    {
        Buffer& c = capture_[index];
        if (!c.queued || c.done)
        {
            continue;
        }
        const bool oldFormatFrameReady = drainPending_ ? framesBeforeChange_ > 0 : !decodable_.empty();
        if (oldFormatFrameReady && !decodable_.empty())
        {
            if (drainPending_)
            {
                --framesBeforeChange_;
            }
            c.done = true;
            c.timestamp = decodable_.front();
            decodable_.pop_front();
            c.flags = 0;
            if (errorFramesToInject_ > 0)
            {
                --errorFramesToInject_;
                c.flags |= V4L2_BUF_FLAG_ERROR;
            }
            c.bytesused = Pitch() * config_.codedHeight * 3 / 2;
            doneCapture_.push_back(index);
            ++framesProduced;
        }
        else if (drainPending_)
        {
            c.done = true;
            c.flags = V4L2_BUF_FLAG_LAST;
            c.bytesused = 0;
            doneCapture_.push_back(index);
            drainPending_ = false;
            awaitingReconfigure_ = true;
            break;
        }
    }
}

int FakeV4l2Device::Dqbuf(v4l2_buffer* buffer)
{
    if (!buffer->m.planes)
    {
        Violation("DQBUF without a planes array");
        return -EFAULT;
    }
    Produce();
    if (buffer->type == V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE)
    {
        for (uint32_t index = 0; index < output_.size(); ++index)
        {
            Buffer& b = output_[index];
            if (b.queued && b.done)
            {
                b.queued = false;
                b.done = false;
                buffer->index = index;
                buffer->m.planes[0].bytesused = b.bytesused;
                return 0;
            }
        }
        return -EAGAIN;
    }
    if (buffer->type == V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE)
    {
        if (buffer->length != CapturePlanes())
        {
            Violation("DQBUF(CAPTURE) with the wrong plane count");
            return -EINVAL;
        }
        if (lastDequeued_)
        {
            return -EPIPE;
        }
        if (corruptCaptureIndex_ >= 0)
        {
            buffer->index = static_cast<uint32_t>(corruptCaptureIndex_);
            corruptCaptureIndex_ = -1;
            buffer->flags = 0;
            buffer->m.planes[0].bytesused = 1;
            return 0;
        }
        if (doneCapture_.empty())
        {
            return -EAGAIN;
        }
        const uint32_t index = doneCapture_.front();
        doneCapture_.pop_front();
        Buffer& c = capture_[index];
        c.queued = false;
        c.done = false;
        buffer->index = index;
        buffer->flags = c.flags;
        buffer->timestamp = c.timestamp;
        if (CapturePlanes() == 2)
        {
            buffer->m.planes[0].bytesused = c.bytesused ? Pitch() * config_.codedHeight : 0;
            buffer->m.planes[1].bytesused = c.bytesused ? Pitch() * config_.codedHeight / 2 : 0;
        }
        else
        {
            buffer->m.planes[0].bytesused = c.bytesused;
        }
        if (c.flags & V4L2_BUF_FLAG_LAST)
        {
            lastDequeued_ = true;
        }
        return 0;
    }
    return -EINVAL;
}

int FakeV4l2Device::Streamon(int type, bool on)
{
    if (type == V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE)
    {
        if (on && output_.empty())
        {
            Violation("STREAMON(OUTPUT) without buffers");
            return -EINVAL;
        }
        outputStreaming_ = on;
        if (!on)
        {
            for (Buffer& b : output_)
            {
                b = Buffer{};
            }
            outputOrder_.clear();
        }
        Produce();
        return 0;
    }
    if (type == V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE)
    {
        if (on && capture_.empty())
        {
            Violation("STREAMON(CAPTURE) without buffers");
            return -EINVAL;
        }
        captureStreaming_ = on;
        if (!on)
        {
            for (Buffer& b : capture_)
            {
                b = Buffer{};
            }
            doneCapture_.clear();
            lastDequeued_ = false;
            awaitingReconfigure_ = false;
        }
        Produce();
        return 0;
    }
    return -EINVAL;
}

int FakeV4l2Device::Dqevent(v4l2_event* event)
{
    if (events_.empty())
    {
        return -ENOENT;
    }
    *event = events_.front();
    events_.pop_front();
    event->pending = static_cast<uint32_t>(events_.size());
    return 0;
}

int FakeV4l2Device::GSelection(v4l2_selection* selection)
{
    if (!config_.supportsSelection)
    {
        return -ENOTTY;
    }
    if (config_.selectionOnlyMplaneType && selection->type == V4L2_BUF_TYPE_VIDEO_CAPTURE)
    {
        return -EINVAL;
    }
    if (selection->type != V4L2_BUF_TYPE_VIDEO_CAPTURE &&
        selection->type != V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE)
    {
        return -EINVAL;
    }
    if (selection->target != V4L2_SEL_TGT_COMPOSE)
    {
        return -EINVAL;
    }
    selection->r.left = 0;
    selection->r.top = 0;
    selection->r.width = config_.visibleWidth;
    selection->r.height = config_.visibleHeight;
    return 0;
}

int FakeV4l2Device::GCtrl(v4l2_control* control)
{
    if (control->id == V4L2_CID_MIN_BUFFERS_FOR_CAPTURE && config_.minBuffersForCapture > 0)
    {
        control->value = config_.minBuffersForCapture;
        return 0;
    }
    return -EINVAL;
}

int FakeV4l2Device::Expbuf(v4l2_exportbuffer* request)
{
    if (request->type != V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE || request->index >= capture_.size() ||
        request->plane >= CapturePlanes())
    {
        Violation("EXPBUF of a nonexistent buffer/plane");
        return -EINVAL;
    }
    const int fd = ::open("/dev/null", O_RDONLY | O_CLOEXEC);
    if (fd < 0)
    {
        return -errno;
    }
    exportedFds_.insert(fd);
    request->fd = fd;
    return 0;
}

int FakeV4l2Device::Poll(short events, int /*timeoutMs*/, short* revents)
{
    ++pollCalls;
    Produce();
    short ready = 0;
    if ((events & POLLPRI) && !events_.empty())
    {
        ready |= POLLPRI;
    }
    if ((events & POLLOUT) &&
        std::any_of(output_.begin(), output_.end(), [](const Buffer& b) { return b.queued && b.done; }))
    {
        ready |= POLLOUT;
    }
    if (captureStreaming_ && (!doneCapture_.empty() || lastDequeued_ || corruptCaptureIndex_ >= 0))
    {
        ready |= POLLIN | POLLRDNORM;
    }
    if (!captureStreaming_ && config_.pollErrWhenCaptureIdle)
    {
        ready |= POLLERR;
    }
    *revents = ready;
    return ready ? 1 : 0;
}

void FakeV4l2Device::ChangeResolution(uint32_t codedWidth, uint32_t codedHeight,
                                      uint32_t visibleWidth, uint32_t visibleHeight)
{
    config_.codedWidth = codedWidth;
    config_.codedHeight = codedHeight;
    config_.visibleWidth = visibleWidth;
    config_.visibleHeight = visibleHeight;
    if (!headersSeen_)
    {
        return; // a driver only reports a format change after it has parsed a format
    }
    v4l2_event event{};
    event.type = V4L2_EVENT_SOURCE_CHANGE;
    event.u.src_change.changes = V4L2_EVENT_SRC_CH_RESOLUTION;
    event.sequence = eventSequence_++;
    events_.push_back(event);
    drainPending_ = true;
    framesBeforeChange_ = decodable_.size();
    Produce();
}

} // namespace oxr::frame::test
