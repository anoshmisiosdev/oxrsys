// SPDX-License-Identifier: MPL-2.0

#include "RenderPoseStore.h"

#include <algorithm>

namespace oxr::frame
{

void RenderPoseStore::Store(const ReceivedRenderPose& pose)
{
    std::lock_guard<std::mutex> lock(mutex_);
    latest_ = pose;
    haveLatest_ = true;
    const int64_t key = KeyUs(pose.presentationTimeNs);
    for (ReceivedRenderPose& existing : poses_)
    {
        if (KeyUs(existing.presentationTimeNs) == key)
        {
            existing = pose;
            return;
        }
    }
    poses_.push_back(pose);
    while (poses_.size() > kMaxPoses)
    {
        poses_.pop_front();
    }
}

bool RenderPoseStore::Take(int64_t presentationTimeUs, ReceivedRenderPose* out)
{
    std::lock_guard<std::mutex> lock(mutex_);
    for (auto it = poses_.begin(); it != poses_.end(); ++it)
    {
        if (KeyUs(it->presentationTimeNs) == presentationTimeUs)
        {
            if (out)
            {
                *out = *it;
            }
            poses_.erase(poses_.begin(), std::next(it));
            return true;
        }
    }
    // Poses can arrive out of order relative to each other; drop only the ones older than the frame.
    poses_.erase(std::remove_if(poses_.begin(), poses_.end(),
                                [presentationTimeUs](const ReceivedRenderPose& pose) {
                                    return KeyUs(pose.presentationTimeNs) < presentationTimeUs;
                                }),
                 poses_.end());
    return false;
}

RenderPoseStore::ResolveResult RenderPoseStore::Resolve(int64_t presentationTimeUs,
                                                        int64_t displayPeriodNs,
                                                        int64_t previousShownUs,
                                                        bool allowFallback)
{
    ResolveResult result;
    if (Take(presentationTimeUs, &result.pose))
    {
        result.found = true;
        return result;
    }
    if (!allowFallback)
    {
        return result;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    if (!haveLatest_)
    {
        return result;
    }
    const int64_t latestUs = KeyUs(latest_.presentationTimeNs);
    if (latestUs <= 0 || latestUs > presentationTimeUs)
    {
        return result;
    }
    if (previousShownUs > 0 && latestUs < previousShownUs)
    {
        return result;
    }
    const int64_t maxAgeUs = std::max<int64_t>(std::max<int64_t>(displayPeriodNs, 0) / 1000 * 2,
                                               50000);
    if (presentationTimeUs - latestUs > maxAgeUs)
    {
        return result;
    }
    result.found = true;
    result.usedFallback = true;
    result.pose = latest_;
    return result;
}

void RenderPoseStore::Clear()
{
    std::lock_guard<std::mutex> lock(mutex_);
    poses_.clear();
    haveLatest_ = false;
    latest_ = ReceivedRenderPose{};
}

size_t RenderPoseStore::Size() const
{
    std::lock_guard<std::mutex> lock(mutex_);
    return poses_.size();
}

} // namespace oxr::frame
