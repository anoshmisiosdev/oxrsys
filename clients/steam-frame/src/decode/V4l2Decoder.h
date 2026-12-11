// SPDX-License-Identifier: MPL-2.0
//
// Stateful V4L2 memory-to-memory decoder (H.264 / H.265 -> NV12), following the kernel's
// "Memory-to-Memory Stateful Video Decoder Interface". On the Steam Frame this is the Qualcomm
// iris driver. Decoded CAPTURE buffers are handed out as DMA-BUF fds for zero-copy Vulkan import.
//
// Threading: not thread safe. One thread owns the decoder and calls Submit/Pump/ReleaseFrame.
// Lifetime: a reconnect or codec switch destroys the decoder and makes a new one; there is no
// in-place flush because drivers do not reliably re-signal the stream format after one.

#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "V4l2Device.h"

namespace oxr::frame
{

enum class DecoderCodec : uint8_t
{
    H264,
    H265,
};

const char* DecoderCodecName(DecoderCodec codec);

struct DecodedPlane
{
    // Owned by the decoder; valid until the frame's generation is retired. Importers that take
    // ownership (Vulkan VkImportMemoryFdInfoKHR does on success) must dup() it first.
    int dmabufFd = -1;
    uint32_t offset = 0;
    uint32_t pitch = 0;
};

struct DecodedFrame
{
    uint32_t bufferIndex = 0;
    uint64_t generation = 0;  // CAPTURE allocation generation; ReleaseFrame needs it back
    uint64_t tag = 0;         // the tag passed to Submit() for the access unit that produced it
    uint32_t pixelFormat = 0; // V4L2_PIX_FMT_NV12 or V4L2_PIX_FMT_NV12M
    uint32_t allocWidth = 0;  // allocated (coded, aligned) size
    uint32_t allocHeight = 0;
    uint32_t visibleX = 0; // displayable rectangle inside the allocation
    uint32_t visibleY = 0;
    uint32_t visibleWidth = 0;
    uint32_t visibleHeight = 0;
    DecodedPlane luma;
    DecodedPlane chroma; // same fd as luma for single-plane NV12
};

class V4l2Decoder
{
public:
    struct Config
    {
        DecoderCodec codec = DecoderCodec::H265;
        uint32_t initialWidth = 1920; // hint only; the stream headers decide
        uint32_t initialHeight = 1920;
        uint32_t bitstreamBufferSize = 4u * 1024u * 1024u;
        uint32_t outputBufferCount = 6;
        uint32_t extraCaptureBuffers = 4; // on top of V4L2_CID_MIN_BUFFERS_FOR_CAPTURE
        uint32_t maxCaptureBuffers = 32;
        // Accept only nodes whose driver name matches one of these (empty = any M2M decoder).
        std::vector<std::string> preferredDrivers = {"iris_driver", "qcom-iris", "qcom-venus"};
    };

    struct Callbacks
    {
        std::function<void(const DecodedFrame& frame)> onFrame;
        // A decode error, oversized/rejected access unit or a dropped non-keyframe: the stream needs
        // an IDR to recover. Called at most once until a keyframe is submitted again.
        std::function<void(const char* reason)> onKeyframeNeeded;
        // CAPTURE buffers of this generation were freed (resolution change); renderer should drop
        // any imports made from them once the GPU is done.
        std::function<void(uint64_t generation)> onGenerationRetired;
    };

    enum class State
    {
        Uninitialized,
        WaitingForKeyframe, // OUTPUT streaming, nothing decodable submitted yet
        WaitingForFormat,   // keyframe submitted, waiting for SOURCE_CHANGE
        Decoding,
        Draining,           // resolution change: waiting for the LAST CAPTURE buffer
        Failed,
    };

    enum class SubmitResult
    {
        Queued,
        DroppedNotKeyframe, // waiting for a keyframe
        DroppedNoBuffer,    // all OUTPUT buffers busy (decoder behind); caller should skip the frame
        DroppedTooLarge,    // larger than an OUTPUT buffer
        DroppedEmpty,       // null/empty input
        Failed,             // decoder is in Failed state or a fatal ioctl error happened
    };

    V4l2Decoder(std::unique_ptr<V4l2Device> device, Config config, Callbacks callbacks);
    ~V4l2Decoder();

    V4l2Decoder(const V4l2Decoder&) = delete;
    V4l2Decoder& operator=(const V4l2Decoder&) = delete;

    // Probes caps/format, sets up the OUTPUT queue and starts streaming it.
    bool Initialize(std::string* error);

    // Queues one complete Annex-B access unit. `isKeyframe` must be true for an IDR/IRAP unit that
    // carries (or follows) parameter sets.
    SubmitResult Submit(const uint8_t* data, size_t size, uint64_t tag, bool isKeyframe);

    // Waits up to timeoutMs for device activity and processes it: events, OUTPUT reclaim and
    // decoded CAPTURE buffers (delivered through onFrame). Returns the number of frames delivered,
    // or a negative errno when the decoder failed.
    int Pump(int timeoutMs);

    // Returns a delivered CAPTURE buffer to the driver. Stale generations are ignored.
    void ReleaseFrame(uint32_t bufferIndex, uint64_t generation);

    State GetState() const { return state_; }
    const std::string& GetDriverName() const { return driverName_; }
    uint32_t GetFreeOutputBuffers() const;
    uint32_t GetCaptureBufferCount() const { return static_cast<uint32_t>(capture_.size()); }
    uint32_t GetCaptureBuffersHeldByClient() const;
    uint64_t GetGeneration() const { return generation_; }

    struct Stats
    {
        uint64_t submitted = 0;
        uint64_t delivered = 0;
        uint64_t errorFrames = 0;
        uint64_t droppedNoBuffer = 0;
        uint64_t droppedNotKeyframe = 0;
        uint64_t droppedTooLarge = 0;
        uint64_t resolutionChanges = 0;
    };
    const Stats& GetStats() const { return stats_; }

    // Converts a Submit() tag to/from a V4L2 timestamp (exposed for tests).
    static void TagToTimeval(uint64_t tag, long* seconds, long* microseconds);
    static uint64_t TimevalToTag(long seconds, long microseconds);

private:
    struct OutputBuffer
    {
        void* mapping = nullptr;
        size_t length = 0;
        bool queued = false;
    };

    struct CaptureBuffer
    {
        int fds[2] = {-1, -1};
        uint32_t planeOffsets[2] = {0, 0};
        bool queued = false;
        bool heldByClient = false;
    };

    // A CAPTURE buffer of a previous allocation still held by the client after a format change.
    struct RetiredBuffer
    {
        uint64_t generation = 0;
        uint32_t index = 0;
        int fds[2] = {-1, -1};
    };

    bool CheckCapabilities(std::string* error);
    bool SetupOutputQueue(std::string* error);
    bool ReclaimOutputBuffers();
    int FindFreeOutputBuffer();
    bool ProcessEvents();
    bool ConfigureCapture();
    bool ChooseCaptureFormat();
    void ReleaseCaptureBuffers();
    bool QueueCaptureBuffer(uint32_t index);
    int DequeueCaptureBuffers();
    void Fail(const char* what, int error);
    void RequestKeyframe(const char* reason);

    std::unique_ptr<V4l2Device> device_;
    Config config_;
    Callbacks callbacks_;
    State state_ = State::Uninitialized;
    std::string driverName_;
    uint32_t outputPixelFormat_ = 0;

    std::vector<OutputBuffer> output_;
    std::vector<CaptureBuffer> capture_;
    std::vector<RetiredBuffer> retired_;
    bool captureStreaming_ = false;
    bool needKeyframe_ = true;       // gate: drop non-keyframes until an IDR is queued
    bool keyframeRequested_ = false; // onKeyframeNeeded already fired for this gap
    uint64_t generation_ = 0;
    int lastError_ = 0;

    // Current CAPTURE format.
    uint32_t capturePixelFormat_ = 0;
    uint32_t captureWidth_ = 0;
    uint32_t captureHeight_ = 0;
    uint32_t capturePlanes_ = 0;
    uint32_t capturePitch_[2] = {0, 0};
    uint32_t visible_[4] = {0, 0, 0, 0};

    Stats stats_;
};

// Opens the first candidate node that initializes as a decoder for config.codec.
std::unique_ptr<V4l2Decoder> CreateV4l2Decoder(const V4l2Decoder::Config& config,
                                               const V4l2Decoder::Callbacks& callbacks,
                                               const std::vector<std::string>& candidates,
                                               const V4l2DeviceOpener& opener,
                                               std::string* error);

} // namespace oxr::frame
