// SPDX-License-Identifier: MPL-2.0
//
// Owns the V4L2 decoder on its own thread: takes access units from the network, publishes decoded
// frames to the renderer and gives back frames the GPU is done with.

#pragma once

#include <atomic>
#include <deque>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "core/Handoff.h"
#include "decode/V4l2Decoder.h"

namespace oxr::frame
{

struct StreamFrame
{
    DecodedFrame frame;
    uint32_t decoderSerial = 0;
    int64_t presentationTimeUs = 0;
    int64_t receiveTimeNs = 0; // when its access unit arrived (steady clock); 0 = unknown

    // Unique per decoder instance + allocation generation + buffer: the renderer's import key.
    uint64_t ImportKey() const
    {
        return (static_cast<uint64_t>(decoderSerial) << 40) |
               ((frame.generation & 0xFFFFFFu) << 16) | (frame.bufferIndex & 0xFFFFu);
    }
};

// Masks for StreamRenderer::Retire.
constexpr uint64_t kImportKeySerialMask = ~((1ull << 40) - 1);
constexpr uint64_t kImportKeyGenerationMask = ~((1ull << 16) - 1);

class DecodeThread
{
public:
    struct Callbacks
    {
        std::function<void(uint32_t reasonFlags, uint32_t detail)> requestKeyframe;
    };

    DecodeThread(AccessUnitQueue& input, FrameMailbox<StreamFrame>& output, Callbacks callbacks);
    ~DecodeThread();

    void Start();
    void Stop();

    // Render thread: import-key (mask, value) pairs whose images must be destroyed.
    std::vector<std::pair<uint64_t, uint64_t>> TakeRetirements();

    std::string Status() const;

private:
    void Run();
    bool EnsureDecoder(StreamCodec codec);
    void DestroyDecoder();
    void ReturnReleasedFrames();

    AccessUnitQueue& input_;
    FrameMailbox<StreamFrame>& output_;
    Callbacks callbacks_;
    std::atomic<bool> running_{false};
    std::thread thread_;

    std::unique_ptr<V4l2Decoder> decoder_;
    StreamCodec codec_ = StreamCodec::H265;
    uint32_t serial_ = 0;
    int64_t retryAfterNs_ = 0;

    // tag -> receive time of recently submitted access units (decoder thread only)
    std::deque<std::pair<uint64_t, int64_t>> receiveTimes_;

    mutable std::mutex mutex_;
    std::vector<std::pair<uint64_t, uint64_t>> retirements_;
    std::string status_ = "waiting for video";
};

} // namespace oxr::frame
