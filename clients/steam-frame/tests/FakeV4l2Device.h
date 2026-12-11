// SPDX-License-Identifier: MPL-2.0
//
// A simulated V4L2 stateful (M2M, multi-planar) video decoder implementing enough of the kernel
// interface to drive V4l2Decoder: capabilities, formats, buffers, events, selection, controls,
// DMA-BUF export and poll. It also polices the decoder: any misuse that a real vb2 queue would
// reject is recorded in `violations`.

#pragma once

#include <linux/videodev2.h>

#include <cstdint>
#include <deque>
#include <map>
#include <memory>
#include <set>
#include <string>
#include <vector>

#include "decode/V4l2Device.h"

namespace oxr::frame::test
{

constexpr uint32_t kFourccQc08c = v4l2_fourcc('Q', '0', '8', 'C'); // compressed (UBWC) output

struct FakeV4l2Config
{
    std::string driver = "iris_driver";
    uint32_t deviceCaps = V4L2_CAP_VIDEO_M2M_MPLANE | V4L2_CAP_STREAMING;
    std::vector<uint32_t> outputFormats = {V4L2_PIX_FMT_H264, V4L2_PIX_FMT_HEVC};
    std::vector<uint32_t> captureFormats = {kFourccQc08c, V4L2_PIX_FMT_NV12};
    uint32_t defaultCaptureFormat = kFourccQc08c; // what G_FMT reports before S_FMT
    uint32_t codedWidth = 1920;   // allocation size
    uint32_t codedHeight = 1088;
    uint32_t visibleWidth = 1920; // compose rect
    uint32_t visibleHeight = 1080;
    bool supportsSelection = true;
    bool selectionOnlyMplaneType = false; // reject the single-planar type for G_SELECTION
    int minBuffersForCapture = 4;         // <= 0: control not supported
    uint32_t pitchAlignment = 128;
    uint32_t maxOutputBuffers = 16;
    uint32_t outputBufferSize = 2u * 1024u * 1024u;
    bool pollErrWhenCaptureIdle = true; // like many drivers before CAPTURE streams
    bool requireKeyframeForHeaders = true; // SOURCE_CHANGE only after a keyframe-flagged buffer
};

class FakeV4l2Device final : public V4l2Device
{
public:
    explicit FakeV4l2Device(FakeV4l2Config config, std::string path = "/dev/fake-video0");
    ~FakeV4l2Device() override;

    int Ioctl(unsigned long request, void* arg) override;
    void* Map(size_t length, off_t offset) override;
    void Unmap(void* address, size_t length) override;
    int Poll(short events, int timeoutMs, short* revents) override;
    const std::string& Path() const override { return path_; }

    // ---- test controls (call between decoder operations)
    // Fail `request` with -error the next `times` calls (times < 0: forever).
    void FailIoctl(unsigned long request, int error, int times = 1);
    // Flag the next `count` decoded frames with V4L2_BUF_FLAG_ERROR.
    void InjectErrorFrames(int count) { errorFramesToInject_ += count; }
    // Mid-stream resolution change: event now, LAST buffer after pending frames.
    void ChangeResolution(uint32_t codedWidth, uint32_t codedHeight, uint32_t visibleWidth,
                          uint32_t visibleHeight);
    // Makes the next CAPTURE DQBUF report this (bogus) buffer index.
    void CorruptNextCaptureIndex(uint32_t index) { corruptCaptureIndex_ = static_cast<int64_t>(index); }
    // Stop producing frames (decoder "busy"); bitstream buffers stay queued.
    void SetStalled(bool stalled) { stalled_ = stalled; }

    // ---- observations
    std::vector<std::string> violations;
    int captureReqbufsCalls = 0;
    int pollCalls = 0;
    uint32_t outputQueued() const;
    uint32_t captureQueued() const;
    // Exported DMA-BUF fds that are still open (numbers get reused, so check each one).
    size_t OpenExportedFds() const;
    uint64_t framesProduced = 0;

private:
    struct Buffer
    {
        bool queued = false;  // owned by the driver
        bool done = false;    // ready for DQBUF
        uint32_t bytesused = 0;
        uint32_t flags = 0;
        timeval timestamp{};
    };

    int QueryCap(v4l2_capability* caps);
    int EnumFmt(v4l2_fmtdesc* desc);
    int GFmt(v4l2_format* format);
    int SFmt(v4l2_format* format);
    int Reqbufs(v4l2_requestbuffers* request);
    int Querybuf(v4l2_buffer* buffer);
    int Qbuf(v4l2_buffer* buffer);
    int Dqbuf(v4l2_buffer* buffer);
    int Streamon(int type, bool on);
    int Dqevent(v4l2_event* event);
    int GSelection(v4l2_selection* selection);
    int GCtrl(v4l2_control* control);
    int Expbuf(v4l2_exportbuffer* request);
    void Produce();
    void FillCaptureFormat(v4l2_pix_format_mplane* pix) const;
    uint32_t CapturePlanes() const;
    uint32_t Pitch() const;
    void Violation(const std::string& what);

    FakeV4l2Config config_;
    std::string path_;
    std::map<unsigned long, std::pair<int, int>> failures_; // request -> (errno, remaining)

    uint32_t outputFormat_ = 0;
    uint32_t captureFormat_ = 0;
    bool outputStreaming_ = false;
    bool captureStreaming_ = false;
    bool sourceChangeSubscribed_ = false;
    std::vector<Buffer> output_;
    std::vector<Buffer> capture_;
    std::map<off_t, std::pair<void*, size_t>> mappings_;
    std::set<int> exportedFds_;

    bool headersSeen_ = false;
    std::deque<timeval> decodable_; // bitstream buffers consumed, frames not yet emitted
    std::deque<uint32_t> doneCapture_; // CAPTURE buffers ready for DQBUF, in decode order
    std::deque<uint32_t> outputOrder_; // queued OUTPUT buffers in QBUF order (drivers decode in order)
    std::deque<v4l2_event> events_;
    int errorFramesToInject_ = 0;
    bool stalled_ = false;
    bool drainPending_ = false;  // resolution change: emit LAST after the pre-change frames
    size_t framesBeforeChange_ = 0; // decodable frames that still belong to the old format
    bool awaitingReconfigure_ = false; // LAST emitted; new frames wait for CAPTURE restart
    bool lastDequeued_ = false;  // CAPTURE returns EPIPE until restarted
    int64_t corruptCaptureIndex_ = -1;
    uint32_t eventSequence_ = 0;
};

} // namespace oxr::frame::test
