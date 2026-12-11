// SPDX-License-Identifier: MPL-2.0
//
// Holds the head poses the host rendered each frame with, keyed by presentation time in
// microseconds (the same key the decoder echoes back), and resolves the pose for a decoded frame.
// Thread safe: the network thread stores, the render thread resolves.

#pragma once

#include <cstddef>
#include <cstdint>
#include <deque>
#include <mutex>

#include "VideoReassembler.h"

namespace oxr::frame
{

class RenderPoseStore
{
public:
    static constexpr size_t kMaxPoses = 128;

    void Store(const ReceivedRenderPose& pose);

    // Exact match by presentation time (µs). Consumes it and every older pose. On a miss, poses
    // older than the requested time are discarded.
    bool Take(int64_t presentationTimeUs, ReceivedRenderPose* out);

    struct ResolveResult
    {
        bool found = false;
        bool usedFallback = false;
        ReceivedRenderPose pose;
    };

    // Exact match first; otherwise the latest stored pose when it is (a) not newer than the frame,
    // (b) not older than the pose shown previously (previousShownUs, 0 = none) and (c) at most
    // max(2 * display period, 50 ms) older than the frame. allowFallback=false disables (2).
    ResolveResult Resolve(int64_t presentationTimeUs, int64_t displayPeriodNs,
                          int64_t previousShownUs, bool allowFallback);

    void Clear();
    size_t Size() const;

    static int64_t KeyUs(int64_t presentationTimeNs) { return presentationTimeNs / 1000; }

private:
    mutable std::mutex mutex_;
    std::deque<ReceivedRenderPose> poses_;
    bool haveLatest_ = false;
    ReceivedRenderPose latest_;
};

} // namespace oxr::frame
