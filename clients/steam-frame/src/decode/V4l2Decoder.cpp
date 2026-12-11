// SPDX-License-Identifier: MPL-2.0

#include "V4l2Decoder.h"

#include <fcntl.h>
#include <linux/videodev2.h>
#include <poll.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cstring>
#include <thread>

#include "../core/Log.h"

namespace oxr::frame
{
namespace
{
constexpr uint32_t kMaxDimension = 8192;
constexpr int kMaxEventsPerPump = 64;
constexpr int kMaxDequeuePerPump = 64;

uint32_t PixelFormatForCodec(DecoderCodec codec)
{
    return codec == DecoderCodec::H264 ? V4L2_PIX_FMT_H264 : V4L2_PIX_FMT_HEVC;
}

std::string FourccToString(uint32_t fourcc)
{
    char text[5] = {static_cast<char>(fourcc & 0xff), static_cast<char>((fourcc >> 8) & 0xff),
                    static_cast<char>((fourcc >> 16) & 0xff),
                    static_cast<char>((fourcc >> 24) & 0xff), 0};
    for (int i = 0; i < 4; ++i)
    {
        if (text[i] < 0x20 || text[i] > 0x7e)
        {
            text[i] = '?';
        }
    }
    return text;
}

std::string BoundedString(const uint8_t* bytes, size_t capacity)
{
    size_t length = 0;
    while (length < capacity && bytes[length] != 0)
    {
        ++length;
    }
    return std::string(reinterpret_cast<const char*>(bytes), length);
}

void CloseFd(int& fd)
{
    if (fd >= 0)
    {
        ::close(fd);
        fd = -1;
    }
}
} // namespace

const char* DecoderCodecName(DecoderCodec codec)
{
    return codec == DecoderCodec::H264 ? "H.264" : "H.265";
}

void V4l2Decoder::TagToTimeval(uint64_t tag, long* seconds, long* microseconds)
{
    *seconds = static_cast<long>(tag / 1000000ull);
    *microseconds = static_cast<long>(tag % 1000000ull);
}

uint64_t V4l2Decoder::TimevalToTag(long seconds, long microseconds)
{
    if (seconds < 0 || microseconds < 0)
    {
        return 0;
    }
    return static_cast<uint64_t>(seconds) * 1000000ull + static_cast<uint64_t>(microseconds);
}

V4l2Decoder::V4l2Decoder(std::unique_ptr<V4l2Device> device, Config config, Callbacks callbacks)
    : device_(std::move(device)), config_(std::move(config)), callbacks_(std::move(callbacks))
{
}

V4l2Decoder::~V4l2Decoder()
{
    if (!device_)
    {
        return;
    }
    int type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
    device_->Ioctl(VIDIOC_STREAMOFF, &type);
    type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
    device_->Ioctl(VIDIOC_STREAMOFF, &type);

    for (CaptureBuffer& buffer : capture_)
    {
        CloseFd(buffer.fds[0]);
        CloseFd(buffer.fds[1]);
    }
    capture_.clear();
    for (RetiredBuffer& retired : retired_)
    {
        CloseFd(retired.fds[0]);
        CloseFd(retired.fds[1]);
    }
    retired_.clear();

    for (OutputBuffer& buffer : output_)
    {
        if (buffer.mapping)
        {
            device_->Unmap(buffer.mapping, buffer.length);
        }
    }
    output_.clear();

    v4l2_requestbuffers request{};
    request.count = 0;
    request.memory = V4L2_MEMORY_MMAP;
    request.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
    device_->Ioctl(VIDIOC_REQBUFS, &request);
    request = {};
    request.memory = V4L2_MEMORY_MMAP;
    request.type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
    device_->Ioctl(VIDIOC_REQBUFS, &request);
}

bool V4l2Decoder::Initialize(std::string* error)
{
    std::string localError;
    std::string& message = error ? *error : localError;
    if (!device_)
    {
        message = "no device";
        state_ = State::Failed;
        return false;
    }
    if (state_ != State::Uninitialized)
    {
        message = "already initialized";
        return false;
    }
    if (config_.outputBufferCount == 0 || config_.bitstreamBufferSize == 0)
    {
        message = "invalid decoder configuration";
        state_ = State::Failed;
        return false;
    }
    if (!CheckCapabilities(&message) || !SetupOutputQueue(&message))
    {
        state_ = State::Failed;
        return false;
    }
    state_ = State::WaitingForKeyframe;
    OXRF_LOGI("V4L2 decoder ready on %s (%s, %s, %zu bitstream buffers of %zu bytes)",
              device_->Path().c_str(), driverName_.c_str(), DecoderCodecName(config_.codec),
              output_.size(), output_.empty() ? size_t{0} : output_[0].length);
    return true;
}

bool V4l2Decoder::CheckCapabilities(std::string* error)
{
    v4l2_capability caps{};
    const int result = device_->Ioctl(VIDIOC_QUERYCAP, &caps);
    if (result != 0)
    {
        *error = "VIDIOC_QUERYCAP failed: " + std::string(std::strerror(-result));
        return false;
    }
    driverName_ = BoundedString(caps.driver, sizeof(caps.driver));
    const uint32_t deviceCaps =
        (caps.capabilities & V4L2_CAP_DEVICE_CAPS) ? caps.device_caps : caps.capabilities;
    if (!(deviceCaps & V4L2_CAP_VIDEO_M2M_MPLANE) || !(deviceCaps & V4L2_CAP_STREAMING))
    {
        *error = "not a multi-planar streaming M2M device (driver " + driverName_ + ")";
        return false;
    }
    if (!config_.preferredDrivers.empty() &&
        std::find(config_.preferredDrivers.begin(), config_.preferredDrivers.end(), driverName_) ==
            config_.preferredDrivers.end())
    {
        *error = "driver " + driverName_ + " is not a known hardware decoder";
        return false;
    }

    outputPixelFormat_ = PixelFormatForCodec(config_.codec);
    bool supported = false;
    for (uint32_t index = 0; index < 256; ++index)
    {
        v4l2_fmtdesc desc{};
        desc.index = index;
        desc.type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
        if (device_->Ioctl(VIDIOC_ENUM_FMT, &desc) != 0)
        {
            break;
        }
        if (desc.pixelformat == outputPixelFormat_)
        {
            supported = true;
            break;
        }
    }
    if (!supported)
    {
        *error = std::string(DecoderCodecName(config_.codec)) + " is not supported by " +
                 driverName_;
        return false;
    }
    return true;
}

bool V4l2Decoder::SetupOutputQueue(std::string* error)
{
    v4l2_format format{};
    format.type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
    format.fmt.pix_mp.pixelformat = outputPixelFormat_;
    format.fmt.pix_mp.width = std::min(config_.initialWidth, kMaxDimension);
    format.fmt.pix_mp.height = std::min(config_.initialHeight, kMaxDimension);
    format.fmt.pix_mp.num_planes = 1;
    format.fmt.pix_mp.plane_fmt[0].sizeimage = config_.bitstreamBufferSize;
    int result = device_->Ioctl(VIDIOC_S_FMT, &format);
    if (result != 0)
    {
        *error = "VIDIOC_S_FMT(OUTPUT) failed: " + std::string(std::strerror(-result));
        return false;
    }
    if (format.fmt.pix_mp.pixelformat != outputPixelFormat_)
    {
        *error = "driver replaced bitstream format with " +
                 FourccToString(format.fmt.pix_mp.pixelformat);
        return false;
    }

    v4l2_event_subscription subscription{};
    subscription.type = V4L2_EVENT_SOURCE_CHANGE;
    result = device_->Ioctl(VIDIOC_SUBSCRIBE_EVENT, &subscription);
    if (result != 0)
    {
        *error = "cannot subscribe to source change events: " +
                 std::string(std::strerror(-result));
        return false;
    }
    subscription = {};
    subscription.type = V4L2_EVENT_EOS;
    device_->Ioctl(VIDIOC_SUBSCRIBE_EVENT, &subscription); // optional

    v4l2_requestbuffers request{};
    request.count = config_.outputBufferCount;
    request.type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
    request.memory = V4L2_MEMORY_MMAP;
    result = device_->Ioctl(VIDIOC_REQBUFS, &request);
    if (result != 0 || request.count == 0)
    {
        *error = "VIDIOC_REQBUFS(OUTPUT) failed: " +
                 std::string(result ? std::strerror(-result) : "no buffers");
        return false;
    }

    output_.resize(request.count);
    for (uint32_t index = 0; index < request.count; ++index)
    {
        v4l2_plane plane{};
        v4l2_buffer buffer{};
        buffer.type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
        buffer.memory = V4L2_MEMORY_MMAP;
        buffer.index = index;
        buffer.length = 1;
        buffer.m.planes = &plane;
        result = device_->Ioctl(VIDIOC_QUERYBUF, &buffer);
        if (result != 0 || plane.length == 0)
        {
            *error = "VIDIOC_QUERYBUF(OUTPUT) failed";
            return false;
        }
        void* mapping = device_->Map(plane.length, static_cast<off_t>(plane.m.mem_offset));
        if (!mapping)
        {
            *error = "mmap of a bitstream buffer failed";
            return false;
        }
        output_[index].mapping = mapping;
        output_[index].length = plane.length;
    }

    int type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
    result = device_->Ioctl(VIDIOC_STREAMON, &type);
    if (result != 0)
    {
        *error = "VIDIOC_STREAMON(OUTPUT) failed: " + std::string(std::strerror(-result));
        return false;
    }
    return true;
}

uint32_t V4l2Decoder::GetFreeOutputBuffers() const
{
    return static_cast<uint32_t>(std::count_if(
        output_.begin(), output_.end(), [](const OutputBuffer& buffer) { return !buffer.queued; }));
}

uint32_t V4l2Decoder::GetCaptureBuffersHeldByClient() const
{
    uint32_t held = static_cast<uint32_t>(
        std::count_if(capture_.begin(), capture_.end(),
                      [](const CaptureBuffer& buffer) { return buffer.heldByClient; }));
    return held + static_cast<uint32_t>(retired_.size());
}

int V4l2Decoder::FindFreeOutputBuffer()
{
    for (size_t index = 0; index < output_.size(); ++index)
    {
        if (!output_[index].queued)
        {
            return static_cast<int>(index);
        }
    }
    return -1;
}

bool V4l2Decoder::ReclaimOutputBuffers()
{
    for (int iteration = 0; iteration < kMaxDequeuePerPump; ++iteration)
    {
        v4l2_plane plane{};
        v4l2_buffer buffer{};
        buffer.type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
        buffer.memory = V4L2_MEMORY_MMAP;
        buffer.length = 1;
        buffer.m.planes = &plane;
        const int result = device_->Ioctl(VIDIOC_DQBUF, &buffer);
        if (result == -EAGAIN || result == -EPIPE)
        {
            return true;
        }
        if (result != 0)
        {
            Fail("VIDIOC_DQBUF(OUTPUT)", result);
            return false;
        }
        if (buffer.index >= output_.size())
        {
            Fail("driver returned an out-of-range bitstream buffer", -EINVAL);
            return false;
        }
        output_[buffer.index].queued = false;
    }
    return true;
}

void V4l2Decoder::RequestKeyframe(const char* reason)
{
    needKeyframe_ = true;
    if (keyframeRequested_)
    {
        return;
    }
    keyframeRequested_ = true;
    OXRF_LOGW("decoder needs a keyframe: %s", reason);
    if (callbacks_.onKeyframeNeeded)
    {
        callbacks_.onKeyframeNeeded(reason);
    }
}

V4l2Decoder::SubmitResult V4l2Decoder::Submit(const uint8_t* data, size_t size, uint64_t tag,
                                              bool isKeyframe)
{
    if (state_ == State::Failed || state_ == State::Uninitialized)
    {
        return SubmitResult::Failed;
    }
    if (!data || size == 0)
    {
        return SubmitResult::DroppedEmpty;
    }
    if (needKeyframe_ && !isKeyframe)
    {
        ++stats_.droppedNotKeyframe;
        RequestKeyframe("waiting for a keyframe");
        return SubmitResult::DroppedNotKeyframe;
    }

    int index = FindFreeOutputBuffer();
    if (index < 0)
    {
        if (!ReclaimOutputBuffers())
        {
            return SubmitResult::Failed;
        }
        index = FindFreeOutputBuffer();
    }
    if (index < 0)
    {
        ++stats_.droppedNoBuffer;
        // Later frames reference this one; skipping it means corruption until the next IDR.
        RequestKeyframe("decoder fell behind (no free bitstream buffer)");
        return SubmitResult::DroppedNoBuffer;
    }

    OutputBuffer& output = output_[static_cast<size_t>(index)];
    if (size > output.length)
    {
        ++stats_.droppedTooLarge;
        RequestKeyframe("access unit larger than a bitstream buffer");
        return SubmitResult::DroppedTooLarge;
    }

    std::memcpy(output.mapping, data, size);
    v4l2_plane plane{};
    plane.bytesused = static_cast<uint32_t>(size);
    plane.length = static_cast<uint32_t>(output.length);
    v4l2_buffer buffer{};
    buffer.type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
    buffer.memory = V4L2_MEMORY_MMAP;
    buffer.index = static_cast<uint32_t>(index);
    buffer.length = 1;
    buffer.m.planes = &plane;
    buffer.flags = isKeyframe ? V4L2_BUF_FLAG_KEYFRAME : 0;
    long seconds = 0;
    long microseconds = 0;
    TagToTimeval(tag, &seconds, &microseconds);
    buffer.timestamp.tv_sec = static_cast<decltype(buffer.timestamp.tv_sec)>(seconds);
    buffer.timestamp.tv_usec = static_cast<decltype(buffer.timestamp.tv_usec)>(microseconds);
    const int result = device_->Ioctl(VIDIOC_QBUF, &buffer);
    if (result != 0)
    {
        Fail("VIDIOC_QBUF(OUTPUT)", result);
        return SubmitResult::Failed;
    }
    output.queued = true;
    ++stats_.submitted;
    if (isKeyframe)
    {
        needKeyframe_ = false;
        keyframeRequested_ = false;
        if (state_ == State::WaitingForKeyframe)
        {
            state_ = State::WaitingForFormat;
        }
    }
    return SubmitResult::Queued;
}

int V4l2Decoder::Pump(int timeoutMs)
{
    if (state_ == State::Failed)
    {
        return lastError_ < 0 ? lastError_ : -EIO;
    }
    if (state_ == State::Uninitialized)
    {
        return -EINVAL;
    }

    short events = POLLPRI | POLLOUT;
    if (captureStreaming_)
    {
        events |= POLLIN;
    }
    short revents = 0;
    const int pollResult = device_->Poll(events, timeoutMs, &revents);
    if (pollResult < 0)
    {
        if (pollResult == -EINTR)
        {
            return 0;
        }
        Fail("poll", pollResult);
        return lastError_;
    }
    if (pollResult == 0)
    {
        return 0;
    }

    // Before CAPTURE streams, many drivers report POLLERR right away; events still need reading.
    if ((revents & POLLPRI) || !captureStreaming_)
    {
        if (!ProcessEvents())
        {
            return lastError_;
        }
    }
    if (revents & POLLOUT)
    {
        if (!ReclaimOutputBuffers())
        {
            return lastError_;
        }
    }
    int delivered = 0;
    if (captureStreaming_ && (revents & (POLLIN | POLLRDNORM)))
    {
        delivered = DequeueCaptureBuffers();
        if (state_ == State::Failed)
        {
            return lastError_;
        }
    }
    if (delivered == 0 && (revents & POLLERR) && !(revents & (POLLIN | POLLOUT | POLLPRI)) &&
        timeoutMs > 0)
    {
        // Nothing actionable: avoid spinning on a persistent POLLERR.
        std::this_thread::sleep_for(std::chrono::milliseconds(std::min(timeoutMs, 2)));
    }
    return delivered;
}

bool V4l2Decoder::ProcessEvents()
{
    for (int iteration = 0; iteration < kMaxEventsPerPump; ++iteration)
    {
        v4l2_event event{};
        const int result = device_->Ioctl(VIDIOC_DQEVENT, &event);
        if (result == -ENOENT || result == -EAGAIN)
        {
            return true;
        }
        if (result != 0)
        {
            Fail("VIDIOC_DQEVENT", result);
            return false;
        }
        if (event.type == V4L2_EVENT_SOURCE_CHANGE &&
            (event.u.src_change.changes & V4L2_EVENT_SRC_CH_RESOLUTION))
        {
            if (!captureStreaming_)
            {
                if (!ConfigureCapture())
                {
                    return false;
                }
            }
            else if (state_ != State::Draining)
            {
                // Remaining frames arrive first; the buffer flagged LAST ends the old format.
                ++stats_.resolutionChanges;
                state_ = State::Draining;
                OXRF_LOGI("V4L2 decoder: stream format change, draining old buffers");
            }
        }
        else if (event.type == V4L2_EVENT_EOS)
        {
            OXRF_LOGD("V4L2 decoder: end of stream event");
        }
    }
    return true;
}

bool V4l2Decoder::ChooseCaptureFormat()
{
    v4l2_format format{};
    format.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
    int result = device_->Ioctl(VIDIOC_G_FMT, &format);
    if (result != 0)
    {
        Fail("VIDIOC_G_FMT(CAPTURE)", result);
        return false;
    }

    uint32_t wanted = format.fmt.pix_mp.pixelformat;
    if (wanted != V4L2_PIX_FMT_NV12 && wanted != V4L2_PIX_FMT_NV12M)
    {
        bool haveNv12 = false;
        bool haveNv12m = false;
        for (uint32_t index = 0; index < 256; ++index)
        {
            v4l2_fmtdesc desc{};
            desc.index = index;
            desc.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
            if (device_->Ioctl(VIDIOC_ENUM_FMT, &desc) != 0)
            {
                break;
            }
            haveNv12 |= desc.pixelformat == V4L2_PIX_FMT_NV12;
            haveNv12m |= desc.pixelformat == V4L2_PIX_FMT_NV12M;
        }
        if (!haveNv12 && !haveNv12m)
        {
            Fail("the decoder offers no linear NV12 output (only compressed/tiled formats)",
                 -EINVAL);
            return false;
        }
        wanted = haveNv12 ? V4L2_PIX_FMT_NV12 : V4L2_PIX_FMT_NV12M;
        format.fmt.pix_mp.pixelformat = wanted;
        result = device_->Ioctl(VIDIOC_S_FMT, &format);
        if (result != 0)
        {
            Fail("VIDIOC_S_FMT(CAPTURE)", result);
            return false;
        }
    }

    const v4l2_pix_format_mplane& pix = format.fmt.pix_mp;
    const uint32_t expectedPlanes = pix.pixelformat == V4L2_PIX_FMT_NV12M ? 2u : 1u;
    if (pix.pixelformat != V4L2_PIX_FMT_NV12 && pix.pixelformat != V4L2_PIX_FMT_NV12M)
    {
        Fail("driver refused NV12 output", -EINVAL);
        return false;
    }
    if (pix.width == 0 || pix.height == 0 || pix.width > kMaxDimension ||
        pix.height > kMaxDimension || pix.num_planes != expectedPlanes)
    {
        OXRF_LOGE("V4L2 decoder: unusable CAPTURE format %ux%u planes=%u (%s)", pix.width,
                  pix.height, pix.num_planes, FourccToString(pix.pixelformat).c_str());
        Fail("unusable CAPTURE format", -EINVAL);
        return false;
    }
    for (uint32_t plane = 0; plane < expectedPlanes; ++plane)
    {
        if (pix.plane_fmt[plane].bytesperline < pix.width)
        {
            Fail("CAPTURE pitch smaller than the width", -EINVAL);
            return false;
        }
    }
    const uint64_t lumaBytes = static_cast<uint64_t>(pix.plane_fmt[0].bytesperline) * pix.height;
    if (expectedPlanes == 1 && pix.plane_fmt[0].sizeimage < lumaBytes + lumaBytes / 2)
    {
        Fail("single-plane NV12 buffer too small for its chroma plane", -EINVAL);
        return false;
    }

    capturePixelFormat_ = pix.pixelformat;
    captureWidth_ = pix.width;
    captureHeight_ = pix.height;
    capturePlanes_ = expectedPlanes;
    capturePitch_[0] = pix.plane_fmt[0].bytesperline;
    capturePitch_[1] = expectedPlanes == 2 ? pix.plane_fmt[1].bytesperline
                                           : pix.plane_fmt[0].bytesperline;

    // Visible rectangle: COMPOSE target. The selection API historically wants the single-planar
    // type even on multi-planar devices; newer kernels accept both.
    visible_[0] = 0;
    visible_[1] = 0;
    visible_[2] = captureWidth_;
    visible_[3] = captureHeight_;
    for (uint32_t type : {static_cast<uint32_t>(V4L2_BUF_TYPE_VIDEO_CAPTURE),
                          static_cast<uint32_t>(V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE)})
    {
        v4l2_selection selection{};
        selection.type = type;
        selection.target = V4L2_SEL_TGT_COMPOSE;
        if (device_->Ioctl(VIDIOC_G_SELECTION, &selection) != 0)
        {
            continue;
        }
        const v4l2_rect& rect = selection.r;
        if (rect.left >= 0 && rect.top >= 0 && rect.width > 0 && rect.height > 0 &&
            static_cast<uint64_t>(rect.left) + rect.width <= captureWidth_ &&
            static_cast<uint64_t>(rect.top) + rect.height <= captureHeight_)
        {
            visible_[0] = static_cast<uint32_t>(rect.left);
            visible_[1] = static_cast<uint32_t>(rect.top);
            visible_[2] = rect.width;
            visible_[3] = rect.height;
        }
        else
        {
            OXRF_LOGW("V4L2 decoder: ignoring out-of-bounds compose rect %d,%d %ux%u",
                      rect.left, rect.top, rect.width, rect.height);
        }
        break;
    }
    return true;
}

bool V4l2Decoder::ConfigureCapture()
{
    if (!ChooseCaptureFormat())
    {
        return false;
    }

    uint32_t minimum = 4;
    v4l2_control control{};
    control.id = V4L2_CID_MIN_BUFFERS_FOR_CAPTURE;
    if (device_->Ioctl(VIDIOC_G_CTRL, &control) == 0 && control.value > 0 && control.value < 64)
    {
        minimum = static_cast<uint32_t>(control.value);
    }
    const uint32_t wantedCount =
        std::max<uint32_t>(2, std::min(minimum + config_.extraCaptureBuffers,
                                       std::max<uint32_t>(2, config_.maxCaptureBuffers)));

    v4l2_requestbuffers request{};
    request.count = wantedCount;
    request.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
    request.memory = V4L2_MEMORY_MMAP;
    int result = device_->Ioctl(VIDIOC_REQBUFS, &request);
    if (result != 0 || request.count == 0)
    {
        Fail("VIDIOC_REQBUFS(CAPTURE)", result ? result : -ENOMEM);
        return false;
    }
    if (request.count > config_.maxCaptureBuffers + 16)
    {
        Fail("driver allocated an implausible number of CAPTURE buffers", -EINVAL);
        return false;
    }

    capture_.assign(request.count, CaptureBuffer{});
    for (uint32_t index = 0; index < request.count; ++index)
    {
        v4l2_plane planes[VIDEO_MAX_PLANES]{};
        v4l2_buffer buffer{};
        buffer.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
        buffer.memory = V4L2_MEMORY_MMAP;
        buffer.index = index;
        buffer.length = capturePlanes_;
        buffer.m.planes = planes;
        result = device_->Ioctl(VIDIOC_QUERYBUF, &buffer);
        if (result != 0 || buffer.length != capturePlanes_)
        {
            Fail("VIDIOC_QUERYBUF(CAPTURE)", result ? result : -EINVAL);
            return false;
        }
        const uint64_t lumaBytes = static_cast<uint64_t>(capturePitch_[0]) * captureHeight_;
        if (capturePlanes_ == 1 && planes[0].length < lumaBytes + lumaBytes / 2)
        {
            Fail("CAPTURE buffer smaller than its NV12 image", -EINVAL);
            return false;
        }

        CaptureBuffer& capture = capture_[index];
        for (uint32_t plane = 0; plane < capturePlanes_; ++plane)
        {
            v4l2_exportbuffer exportRequest{};
            exportRequest.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
            exportRequest.index = index;
            exportRequest.plane = plane;
            exportRequest.flags = O_CLOEXEC | O_RDONLY;
            result = device_->Ioctl(VIDIOC_EXPBUF, &exportRequest);
            if (result != 0 || exportRequest.fd < 0)
            {
                Fail("VIDIOC_EXPBUF (DMA-BUF export)", result ? result : -EBADF);
                return false;
            }
            capture.fds[plane] = exportRequest.fd;
            capture.planeOffsets[plane] = planes[plane].data_offset;
        }
    }

    int type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
    result = device_->Ioctl(VIDIOC_STREAMON, &type);
    if (result != 0)
    {
        Fail("VIDIOC_STREAMON(CAPTURE)", result);
        return false;
    }
    captureStreaming_ = true;
    ++generation_;
    for (uint32_t index = 0; index < capture_.size(); ++index)
    {
        if (!QueueCaptureBuffer(index))
        {
            return false;
        }
    }
    state_ = State::Decoding;
    OXRF_LOGI("V4L2 decoder: output %ux%u (visible %ux%u at %u,%u) %s, %zu buffers, gen %llu",
              captureWidth_, captureHeight_, visible_[2], visible_[3], visible_[0], visible_[1],
              FourccToString(capturePixelFormat_).c_str(), capture_.size(),
              static_cast<unsigned long long>(generation_));
    return true;
}

bool V4l2Decoder::QueueCaptureBuffer(uint32_t index)
{
    v4l2_plane planes[VIDEO_MAX_PLANES]{};
    v4l2_buffer buffer{};
    buffer.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
    buffer.memory = V4L2_MEMORY_MMAP;
    buffer.index = index;
    buffer.length = capturePlanes_;
    buffer.m.planes = planes;
    const int result = device_->Ioctl(VIDIOC_QBUF, &buffer);
    if (result != 0)
    {
        Fail("VIDIOC_QBUF(CAPTURE)", result);
        return false;
    }
    capture_[index].queued = true;
    return true;
}

void V4l2Decoder::ReleaseCaptureBuffers()
{
    int type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
    device_->Ioctl(VIDIOC_STREAMOFF, &type);
    captureStreaming_ = false;

    const uint64_t oldGeneration = generation_;
    bool anyHeld = false;
    for (uint32_t index = 0; index < capture_.size(); ++index)
    {
        CaptureBuffer& buffer = capture_[index];
        if (buffer.heldByClient)
        {
            // The renderer may not have imported it yet; keep the DMA-BUF open until released.
            RetiredBuffer retired;
            retired.generation = oldGeneration;
            retired.index = index;
            retired.fds[0] = buffer.fds[0];
            retired.fds[1] = buffer.fds[1];
            retired_.push_back(retired);
            buffer.fds[0] = -1;
            buffer.fds[1] = -1;
            anyHeld = true;
        }
        CloseFd(buffer.fds[0]);
        CloseFd(buffer.fds[1]);
    }
    capture_.clear();

    v4l2_requestbuffers request{};
    request.count = 0;
    request.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
    request.memory = V4L2_MEMORY_MMAP;
    device_->Ioctl(VIDIOC_REQBUFS, &request);

    if (!anyHeld && oldGeneration != 0 && callbacks_.onGenerationRetired)
    {
        callbacks_.onGenerationRetired(oldGeneration);
    }
}

int V4l2Decoder::DequeueCaptureBuffers()
{
    int delivered = 0;
    for (int iteration = 0; iteration < kMaxDequeuePerPump && captureStreaming_; ++iteration)
    {
        v4l2_plane planes[VIDEO_MAX_PLANES]{};
        v4l2_buffer buffer{};
        buffer.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
        buffer.memory = V4L2_MEMORY_MMAP;
        buffer.length = capturePlanes_;
        buffer.m.planes = planes;
        const int result = device_->Ioctl(VIDIOC_DQBUF, &buffer);
        if (result == -EAGAIN)
        {
            break;
        }
        bool last = false;
        if (result == -EPIPE)
        {
            // The LAST buffer was already dequeued; only meaningful while draining.
            last = true;
        }
        else if (result != 0)
        {
            Fail("VIDIOC_DQBUF(CAPTURE)", result);
            return delivered;
        }
        else
        {
            if (buffer.index >= capture_.size() || !capture_[buffer.index].queued)
            {
                Fail("driver returned an unknown or unqueued CAPTURE buffer", -EINVAL);
                return delivered;
            }
            CaptureBuffer& capture = capture_[buffer.index];
            capture.queued = false;
            last = (buffer.flags & V4L2_BUF_FLAG_LAST) != 0;
            const bool error = (buffer.flags & V4L2_BUF_FLAG_ERROR) != 0;
            uint64_t payload = 0;
            for (uint32_t plane = 0; plane < capturePlanes_ && plane < buffer.length; ++plane)
            {
                payload += planes[plane].bytesused;
            }

            bool requeue = true;
            if (error)
            {
                ++stats_.errorFrames;
                RequestKeyframe("hardware decode error");
            }
            else if (payload > 0 && callbacks_.onFrame)
            {
                DecodedFrame frame;
                frame.bufferIndex = buffer.index;
                frame.generation = generation_;
                frame.tag = TimevalToTag(buffer.timestamp.tv_sec, buffer.timestamp.tv_usec);
                frame.pixelFormat = capturePixelFormat_;
                frame.allocWidth = captureWidth_;
                frame.allocHeight = captureHeight_;
                frame.visibleX = visible_[0];
                frame.visibleY = visible_[1];
                frame.visibleWidth = visible_[2];
                frame.visibleHeight = visible_[3];
                frame.luma.dmabufFd = capture.fds[0];
                frame.luma.offset = capture.planeOffsets[0];
                frame.luma.pitch = capturePitch_[0];
                if (capturePlanes_ == 2)
                {
                    frame.chroma.dmabufFd = capture.fds[1];
                    frame.chroma.offset = capture.planeOffsets[1];
                }
                else
                {
                    frame.chroma.dmabufFd = capture.fds[0];
                    frame.chroma.offset =
                        capture.planeOffsets[0] + capturePitch_[0] * captureHeight_;
                }
                frame.chroma.pitch = capturePitch_[1];
                capture.heldByClient = true;
                requeue = false;
                ++stats_.delivered;
                ++delivered;
                callbacks_.onFrame(frame);
                if (state_ == State::Failed)
                {
                    return delivered;
                }
            }
            if (requeue && !last && captureStreaming_ && !capture.heldByClient)
            {
                if (!QueueCaptureBuffer(buffer.index))
                {
                    return delivered;
                }
            }
        }

        if (last)
        {
            if (state_ == State::Draining)
            {
                ReleaseCaptureBuffers();
                if (!ConfigureCapture())
                {
                    return delivered;
                }
            }
            else
            {
                // LAST without a pending format change (e.g. driver-side EOS): nothing more will
                // come from this CAPTURE allocation, so set it up again.
                OXRF_LOGW("V4L2 decoder: unexpected LAST buffer, restarting CAPTURE");
                ReleaseCaptureBuffers();
                if (!ConfigureCapture())
                {
                    return delivered;
                }
            }
            break;
        }
    }
    return delivered;
}

void V4l2Decoder::ReleaseFrame(uint32_t bufferIndex, uint64_t generation)
{
    if (generation == generation_ && bufferIndex < capture_.size() &&
        capture_[bufferIndex].heldByClient)
    {
        capture_[bufferIndex].heldByClient = false;
        if (captureStreaming_ && state_ != State::Failed)
        {
            QueueCaptureBuffer(bufferIndex);
        }
        return;
    }

    for (auto it = retired_.begin(); it != retired_.end(); ++it)
    {
        if (it->generation == generation && it->index == bufferIndex)
        {
            CloseFd(it->fds[0]);
            CloseFd(it->fds[1]);
            retired_.erase(it);
            const bool generationStillHeld =
                std::any_of(retired_.begin(), retired_.end(), [generation](const RetiredBuffer& r) {
                    return r.generation == generation;
                });
            if (!generationStillHeld && callbacks_.onGenerationRetired)
            {
                callbacks_.onGenerationRetired(generation);
            }
            return;
        }
    }
    OXRF_LOGD("V4L2 decoder: ignoring release of unknown buffer %u (gen %llu)", bufferIndex,
              static_cast<unsigned long long>(generation));
}

void V4l2Decoder::Fail(const char* what, int error)
{
    if (state_ == State::Failed)
    {
        return;
    }
    lastError_ = error < 0 ? error : -EIO;
    state_ = State::Failed;
    OXRF_LOGE("V4L2 decoder failed: %s (%s)", what, std::strerror(-lastError_));
}

std::unique_ptr<V4l2Decoder> CreateV4l2Decoder(const V4l2Decoder::Config& config,
                                               const V4l2Decoder::Callbacks& callbacks,
                                               const std::vector<std::string>& candidates,
                                               const V4l2DeviceOpener& opener,
                                               std::string* error)
{
    std::string reasons;
    for (const std::string& path : candidates)
    {
        std::unique_ptr<V4l2Device> device = opener ? opener(path) : nullptr;
        if (!device)
        {
            continue;
        }
        auto decoder = std::make_unique<V4l2Decoder>(std::move(device), config, callbacks);
        std::string reason;
        if (decoder->Initialize(&reason))
        {
            return decoder;
        }
        OXRF_LOGD("V4L2: %s rejected: %s", path.c_str(), reason.c_str());
        reasons += path + ": " + reason + "; ";
    }
    if (error)
    {
        *error = reasons.empty() ? "no V4L2 device nodes found" : reasons;
    }
    return nullptr;
}

} // namespace oxr::frame
