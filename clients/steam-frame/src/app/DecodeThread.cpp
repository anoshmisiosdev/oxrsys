// SPDX-License-Identifier: MPL-2.0

#include "DecodeThread.h"

#include <oxrsys/protocol/Protocol.h>

#include <algorithm>
#include <chrono>

#include "core/Log.h"

namespace oxr::frame
{
namespace
{
int64_t NowNs()
{
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
               std::chrono::steady_clock::now().time_since_epoch())
        .count();
}
} // namespace

DecodeThread::DecodeThread(AccessUnitQueue& input, FrameMailbox<StreamFrame>& output, Callbacks callbacks)
    : input_(input), output_(output), callbacks_(std::move(callbacks))
{
}

DecodeThread::~DecodeThread() { Stop(); }

void DecodeThread::Start()
{
    if (running_.exchange(true))
    {
        return;
    }
    thread_ = std::thread([this] { Run(); });
}

void DecodeThread::Stop()
{
    if (!running_.exchange(false))
    {
        return;
    }
    if (thread_.joinable())
    {
        thread_.join();
    }
}

std::vector<std::pair<uint64_t, uint64_t>> DecodeThread::TakeRetirements()
{
    std::lock_guard<std::mutex> lock(mutex_);
    std::vector<std::pair<uint64_t, uint64_t>> out;
    out.swap(retirements_);
    return out;
}

std::string DecodeThread::Status() const
{
    std::lock_guard<std::mutex> lock(mutex_);
    return status_;
}

void DecodeThread::DestroyDecoder()
{
    if (!decoder_)
    {
        return;
    }
    // Frames of this decoder still on the GPU keep their imported memory alive (the import holds its
    // own DMA-BUF reference), so the decoder can go now; the renderer drops the imports afterwards.
    output_.ReleasePending();
    output_.TakeReleases();
    decoder_.reset();
    std::lock_guard<std::mutex> lock(mutex_);
    retirements_.emplace_back(kImportKeySerialMask, static_cast<uint64_t>(serial_) << 40);
}

bool DecodeThread::EnsureDecoder(StreamCodec codec)
{
    const DecoderCodec wanted = codec == StreamCodec::H264 ? DecoderCodec::H264 : DecoderCodec::H265;
    if (decoder_ && codec_ == codec && decoder_->GetState() != V4l2Decoder::State::Failed)
    {
        return true;
    }
    DestroyDecoder();
    if (NowNs() < retryAfterNs_)
    {
        return false;
    }
    ++serial_;
    codec_ = codec;
    const uint32_t serial = serial_;

    V4l2Decoder::Config config;
    config.codec = wanted;
    V4l2Decoder::Callbacks callbacks;
    callbacks.onFrame = [this, serial](const DecodedFrame& frame) {
        StreamFrame out;
        out.frame = frame;
        out.decoderSerial = serial;
        out.presentationTimeUs = static_cast<int64_t>(frame.tag);
        for (const auto& entry : receiveTimes_)
        {
            if (entry.first == frame.tag)
            {
                out.receiveTimeNs = entry.second;
                break;
            }
        }
        output_.Publish(out);
    };
    callbacks.onKeyframeNeeded = [this](const char*) {
        if (callbacks_.requestKeyframe)
        {
            callbacks_.requestKeyframe(protocol::KEYFRAME_REASON_FRAME_LOSS, 0);
        }
    };
    callbacks.onGenerationRetired = [this, serial](uint64_t generation) {
        std::lock_guard<std::mutex> lock(mutex_);
        retirements_.emplace_back(kImportKeyGenerationMask,
                                  (static_cast<uint64_t>(serial) << 40) | ((generation & 0xFFFFFFu) << 16));
    };

    std::string error;
    decoder_ = CreateV4l2Decoder(config, callbacks, ListV4l2CandidateNodes(), OpenV4l2DeviceNode, &error);
    std::lock_guard<std::mutex> lock(mutex_);
    if (!decoder_)
    {
        status_ = std::string("no hardware ") + DecoderCodecName(wanted) + " decoder: " + error;
        OXRF_LOGE("%s", status_.c_str());
        retryAfterNs_ = NowNs() + 2'000'000'000;
        return false;
    }
    status_ = std::string(DecoderCodecName(wanted)) + " on " + decoder_->GetDriverName();
    return true;
}

void DecodeThread::ReturnReleasedFrames()
{
    for (const StreamFrame& frame : output_.TakeReleases())
    {
        if (decoder_ && frame.decoderSerial == serial_)
        {
            decoder_->ReleaseFrame(frame.frame.bufferIndex, frame.frame.generation);
        }
    }
}

void DecodeThread::Run()
{
    while (running_)
    {
        if (auto unit = input_.Pop(decoder_ ? 1 : 5))
        {
            if (EnsureDecoder(unit->codec))
            {
                const uint64_t tag = static_cast<uint64_t>(std::max<int64_t>(0, unit->presentationTimeNs / 1000));
                receiveTimes_.emplace_back(tag, unit->receiveTimeNs);
                if (receiveTimes_.size() > 64)
                {
                    receiveTimes_.pop_front();
                }
                const auto result = decoder_->Submit(unit->data.data(), unit->data.size(), tag, unit->keyframe);
                if (result == V4l2Decoder::SubmitResult::Failed)
                {
                    OXRF_LOGW("decoder failed; recreating it at the next keyframe");
                    DestroyDecoder();
                    input_.Clear();
                    if (callbacks_.requestKeyframe)
                    {
                        callbacks_.requestKeyframe(protocol::KEYFRAME_REASON_STREAM_RECOVERY, 0);
                    }
                }
            }
            else if (callbacks_.requestKeyframe)
            {
                callbacks_.requestKeyframe(protocol::KEYFRAME_REASON_STREAM_RECOVERY, 0);
            }
        }
        if (decoder_)
        {
            if (decoder_->Pump(1) < 0)
            {
                OXRF_LOGW("decoder stopped working; recreating it at the next keyframe");
                DestroyDecoder();
                input_.Clear();
            }
        }
        ReturnReleasedFrames();
    }
    DestroyDecoder();
}

} // namespace oxr::frame
