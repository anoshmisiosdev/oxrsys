// SPDX-License-Identifier: MPL-2.0
//
// Thread handoffs between the network, decoder and render threads.
//
// AccessUnitQueue (network -> decoder): bounded. When the decoder falls behind, queued units are
// dropped and the caller is told to ask the host for a keyframe, instead of latency growing.
//
// FrameMailbox (decoder <-> render): the renderer always shows the newest decoded frame. A frame is
// returned to the decoder only after the GPU finished every command that sampled it (tracked by a
// monotonically increasing GPU "timeline" value), and the return happens on the decoder thread
// because the V4L2 decoder is not thread safe.

#pragma once

#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <mutex>
#include <optional>
#include <utility>
#include <vector>

#include "Bitstream.h"

namespace oxr::frame
{

class AccessUnitQueue
{
public:
    explicit AccessUnitQueue(size_t capacity = 8) : capacity_(capacity == 0 ? 1 : capacity) {}

    // Returns false when the queue overflowed: everything queued was dropped (including `unit`
    // unless it is a keyframe, which then starts the queue afresh) and a keyframe should be
    // requested.
    bool Push(AccessUnit&& unit)
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (closed_)
        {
            return true;
        }
        bool ok = true;
        if (queue_.size() >= capacity_)
        {
            dropped_ += queue_.size();
            queue_.clear();
            ok = false;
            if (!unit.keyframe)
            {
                ++dropped_;
                needKeyframe_ = true;
                cv_.notify_one();
                return false;
            }
        }
        if (needKeyframe_ && !unit.keyframe)
        {
            ++dropped_;
            return ok;
        }
        needKeyframe_ = false;
        queue_.push_back(std::move(unit));
        cv_.notify_one();
        return ok;
    }

    // Waits up to timeoutMs for a unit.
    std::optional<AccessUnit> Pop(int timeoutMs)
    {
        std::unique_lock<std::mutex> lock(mutex_);
        if (queue_.empty() && timeoutMs > 0)
        {
            cv_.wait_for(lock, std::chrono::milliseconds(timeoutMs),
                         [this] { return !queue_.empty() || closed_; });
        }
        if (queue_.empty())
        {
            return std::nullopt;
        }
        AccessUnit unit = std::move(queue_.front());
        queue_.pop_front();
        return unit;
    }

    // Drops everything (reconnect); the next accepted unit must be a keyframe.
    void Clear()
    {
        std::lock_guard<std::mutex> lock(mutex_);
        dropped_ += queue_.size();
        queue_.clear();
        needKeyframe_ = true;
    }

    void Close()
    {
        std::lock_guard<std::mutex> lock(mutex_);
        closed_ = true;
        queue_.clear();
        cv_.notify_all();
    }

    size_t Size() const
    {
        std::lock_guard<std::mutex> lock(mutex_);
        return queue_.size();
    }
    uint64_t Dropped() const
    {
        std::lock_guard<std::mutex> lock(mutex_);
        return dropped_;
    }

private:
    size_t capacity_;
    mutable std::mutex mutex_;
    std::condition_variable cv_;
    std::deque<AccessUnit> queue_;
    bool needKeyframe_ = false;
    bool closed_ = false;
    uint64_t dropped_ = 0;
};

template <typename Frame>
class FrameMailbox
{
public:
    // Decoder thread: offers a newly decoded frame. A previously offered frame that the renderer
    // never took is returned immediately (it was never on the GPU).
    void Publish(Frame frame)
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (pending_)
        {
            releases_.push_back(std::move(*pending_));
            ++skipped_;
        }
        pending_ = std::move(frame);
    }

    // Render thread: returns the newest frame if one arrived since the last call. The frame that
    // was current before must have been retired with RetireCurrent() for the GPU work using it.
    std::optional<Frame> TakeNewest()
    {
        std::lock_guard<std::mutex> lock(mutex_);
        std::optional<Frame> frame = std::move(pending_);
        pending_.reset();
        return frame;
    }

    // Render thread: `frame` is no longer current; it may be returned once the GPU timeline
    // reaches `gpuValue` (the value signaled by the last submission that sampled it).
    void Retire(Frame frame, uint64_t gpuValue)
    {
        std::lock_guard<std::mutex> lock(mutex_);
        inFlight_.emplace_back(gpuValue, std::move(frame));
    }

    // Render thread: the GPU finished everything up to `completedValue`.
    void GpuProgress(uint64_t completedValue)
    {
        std::lock_guard<std::mutex> lock(mutex_);
        for (auto it = inFlight_.begin(); it != inFlight_.end();)
        {
            if (it->first <= completedValue)
            {
                releases_.push_back(std::move(it->second));
                it = inFlight_.erase(it);
            }
            else
            {
                ++it;
            }
        }
    }

    // Decoder thread: frames to hand back to the decoder.
    std::vector<Frame> TakeReleases()
    {
        std::lock_guard<std::mutex> lock(mutex_);
        std::vector<Frame> out;
        out.swap(releases_);
        return out;
    }

    // Shutdown / decoder reset: everything not on the GPU goes back; frames in flight stay until
    // GpuProgress covers them.
    void ReleasePending()
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (pending_)
        {
            releases_.push_back(std::move(*pending_));
            pending_.reset();
        }
    }

    size_t InFlight() const
    {
        std::lock_guard<std::mutex> lock(mutex_);
        return inFlight_.size();
    }
    uint64_t Skipped() const
    {
        std::lock_guard<std::mutex> lock(mutex_);
        return skipped_;
    }

private:
    mutable std::mutex mutex_;
    std::optional<Frame> pending_;
    std::deque<std::pair<uint64_t, Frame>> inFlight_;
    std::vector<Frame> releases_;
    uint64_t skipped_ = 0;
};

} // namespace oxr::frame
