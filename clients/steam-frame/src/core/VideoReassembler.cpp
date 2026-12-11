// SPDX-License-Identifier: MPL-2.0

#include "VideoReassembler.h"

#include <oxrsys/protocol/FecCodec.h>

#include <algorithm>
#include <array>
#include <cstring>
#include <utility>

namespace oxr::frame
{
namespace
{
constexpr size_t kSlot = protocol::MAX_PACKET_PAYLOAD;
constexpr size_t kMaxCompletedRemembered = 64;
} // namespace

VideoReassembler::VideoReassembler(NalSink nalSink, PoseSink poseSink, LossSink lossSink)
    : nalSink_(std::move(nalSink)), poseSink_(std::move(poseSink)), lossSink_(std::move(lossSink))
{
}

bool VideoReassembler::IsOlderFrame(uint32_t frameIndex) const
{
    return haveNewestFrame_ && static_cast<int32_t>(frameIndex - newestFrameIndex_) < 0;
}

uint64_t VideoReassembler::Fingerprint(const uint8_t* payload, size_t size)
{
    // FNV-1a over the size and the first 64 bytes: cheap, and distinct for different video data.
    uint64_t hash = 1469598103934665603ull ^ (static_cast<uint64_t>(size) * 1099511628211ull);
    const size_t length = std::min<size_t>(size, 64);
    for (size_t i = 0; i < length; ++i)
    {
        hash = (hash ^ payload[i]) * 1099511628211ull;
    }
    return hash | 1u; // never 0 (0 marks a missing packet)
}

bool VideoReassembler::IsFinishedKey(uint32_t frameIndex, uint32_t totalPackets) const
{
    if (!haveNewestFrame_ || frameIndex != newestFrameIndex_)
    {
        return false;
    }
    return std::any_of(completed_.begin(), completed_.end(), [&](const Finished& f) {
        return f.frameIndex == frameIndex && f.totalPackets == totalPackets;
    });
}

bool VideoReassembler::IsDuplicateOfFinished(const protocol::VideoPacketHeader& header,
                                             const uint8_t* payload, size_t payloadSize) const
{
    if (!IsFinishedKey(header.frameIndex, header.totalPackets))
    {
        return false;
    }
    const uint64_t fingerprint = Fingerprint(payload, payloadSize);
    return std::any_of(completed_.begin(), completed_.end(), [&](const Finished& f) {
        return f.frameIndex == header.frameIndex && f.totalPackets == header.totalPackets &&
               header.packetIndex < f.fingerprints.size() &&
               f.fingerprints[header.packetIndex] == fingerprint;
    });
}

void VideoReassembler::RememberFinished()
{
    if (completed_.size() >= kMaxCompletedRemembered)
    {
        completed_.erase(completed_.begin());
    }
    Finished finished;
    finished.frameIndex = pending_.frameIndex;
    finished.totalPackets = pending_.totalPackets;
    finished.fingerprints.assign(pending_.totalPackets, 0);
    for (uint32_t i = 0; i < pending_.totalPackets; ++i)
    {
        if (pending_.received[i])
        {
            finished.fingerprints[i] = Fingerprint(
                pending_.data.data() + static_cast<size_t>(i) * kSlot, pending_.sizes[i]);
        }
    }
    completed_.push_back(std::move(finished));
}

void VideoReassembler::Reset()
{
    if (pending_.active && pending_.receivedPackets > 0 &&
        pending_.receivedPackets < pending_.totalPackets)
    {
        ++stats_.unitsDropped;
        if (lossSink_)
        {
            lossSink_(pending_.frameIndex, pending_.receivedPackets, pending_.totalPackets);
        }
    }
    pending_.active = false;
    haveNewestFrame_ = false;
    completed_.clear();
}

void VideoReassembler::Start(const protocol::VideoPacketHeader& header)
{
    Pending& p = pending_;
    p.active = true;
    p.frameIndex = header.frameIndex;
    p.totalPackets = header.totalPackets;
    p.receivedPackets = 0;
    p.presentationTimeNs = header.presentationTimeNs;
    p.flags = static_cast<uint8_t>(header.flags & ~protocol::VIDEO_FLAG_FEC);
    p.codec = header.codec;
    p.usedFec = false;
    const size_t dataBytes = static_cast<size_t>(p.totalPackets) * kSlot;
    if (p.data.size() < dataBytes)
    {
        p.data.resize(dataBytes);
    }
    p.received.assign(p.totalPackets, 0);
    p.sizes.assign(p.totalPackets, 0);
    p.groupCount = fec::GroupCount(p.totalPackets);
    const size_t parityBytes = static_cast<size_t>(p.groupCount) * kSlot;
    if (p.parity.size() < parityBytes)
    {
        p.parity.resize(parityBytes);
    }
    p.parityReceived.assign(p.groupCount, 0);
    p.parityLastSize.assign(p.groupCount, 0);
    p.parityCount = 0;

    if (!haveNewestFrame_ || static_cast<int32_t>(header.frameIndex - newestFrameIndex_) > 0)
    {
        haveNewestFrame_ = true;
        newestFrameIndex_ = header.frameIndex;
        completed_.clear();
    }
}

bool VideoReassembler::TryFecRecovery()
{
    Pending& p = pending_;
    if (!p.active || p.totalPackets == 0)
    {
        return false;
    }
    for (uint32_t group = 0; group < p.groupCount; ++group)
    {
        if (!p.parityReceived[group])
        {
            continue;
        }
        uint32_t start = 0;
        uint32_t end = 0;
        fec::GroupRange(group, p.totalPackets, start, end);
        uint32_t missing = UINT32_MAX;
        uint32_t missingCount = 0;
        for (uint32_t i = start; i < end; ++i)
        {
            if (!p.received[i])
            {
                missing = i;
                ++missingCount;
            }
        }
        if (missingCount != 1)
        {
            continue;
        }

        std::array<const uint8_t*, protocol::FEC_GROUP_SIZE> present{};
        std::array<uint16_t, protocol::FEC_GROUP_SIZE> presentSizes{};
        uint32_t count = 0;
        for (uint32_t i = start; i < end; ++i)
        {
            if (i != missing)
            {
                present[count] = p.data.data() + static_cast<size_t>(i) * kSlot;
                presentSizes[count] = p.sizes[i];
                ++count;
            }
        }
        uint8_t* slot = p.data.data() + static_cast<size_t>(missing) * kSlot;
        fec::Decode(present.data(), presentSizes.data(), count,
                    p.parity.data() + static_cast<size_t>(group) * kSlot, slot);

        uint16_t size = static_cast<uint16_t>(kSlot);
        if (missing == end - 1)
        {
            const uint16_t last = p.parityLastSize[group];
            if (last > 0 && last <= kSlot)
            {
                size = last;
            }
        }
        p.received[missing] = 1;
        p.sizes[missing] = size;
        ++p.receivedPackets;
        p.usedFec = true;
        ++stats_.fecRecoveredPackets;
    }
    return p.receivedPackets == p.totalPackets;
}

void VideoReassembler::Deliver(int64_t receiveTimeNs)
{
    Pending& p = pending_;
    size_t total = 0;
    for (uint32_t i = 0; i < p.totalPackets; ++i)
    {
        total += p.sizes[i];
    }
    const uint8_t* bytes = p.data.data();
    if (p.totalPackets > 1)
    {
        compacted_.resize(total);
        size_t out = 0;
        for (uint32_t i = 0; i < p.totalPackets; ++i)
        {
            std::memcpy(compacted_.data() + out, p.data.data() + static_cast<size_t>(i) * kSlot,
                        p.sizes[i]);
            out += p.sizes[i];
        }
        bytes = compacted_.data();
    }

    ++stats_.unitsDelivered;
    RememberFinished();
    p.active = false;
    if (nalSink_ && total > 0)
    {
        ReassembledNal nal;
        nal.data = bytes;
        nal.size = total;
        nal.frameIndex = p.frameIndex;
        nal.presentationTimeNs = p.presentationTimeNs;
        nal.receiveTimeNs = receiveTimeNs;
        nal.flags = p.flags;
        nal.codec = p.codec;
        nal.recoveredWithFec = p.usedFec;
        nalSink_(nal);
    }
}

void VideoReassembler::Finish(int64_t receiveTimeNs)
{
    if (!pending_.active)
    {
        return;
    }
    if (pending_.receivedPackets == pending_.totalPackets || TryFecRecovery())
    {
        Deliver(receiveTimeNs);
        return;
    }
    Abandon();
}

void VideoReassembler::Abandon()
{
    if (!pending_.active)
    {
        return;
    }
    ++stats_.unitsDropped;
    RememberFinished();
    pending_.active = false;
    if (lossSink_)
    {
        lossSink_(pending_.frameIndex, pending_.receivedPackets, pending_.totalPackets);
    }
}

void VideoReassembler::OnDatagram(const uint8_t* data, size_t size, int64_t receiveTimeNs)
{
    ++stats_.datagrams;
    if (!data || size < sizeof(protocol::VideoPacketHeader))
    {
        ++stats_.malformed;
        return;
    }
    protocol::VideoPacketHeader header;
    std::memcpy(&header, data, sizeof(header));
    const uint8_t* payload = data + sizeof(header);
    size_t payloadSize = size - sizeof(header);
    payloadSize = std::min<size_t>(payloadSize, header.payloadSize);
    payloadSize = std::min<size_t>(payloadSize, kSlot);

    if (header.flags & protocol::VIDEO_FLAG_RENDER_POSE)
    {
        if (payloadSize < 7 * sizeof(float))
        {
            ++stats_.malformed;
            return;
        }
        ReceivedRenderPose pose;
        pose.frameIndex = header.frameIndex;
        pose.presentationTimeNs = header.presentationTimeNs;
        std::memcpy(pose.position, payload, sizeof(pose.position));
        std::memcpy(pose.orientation, payload + sizeof(pose.position), sizeof(pose.orientation));
        ++stats_.renderPoses;
        if (poseSink_)
        {
            poseSink_(pose);
        }
        return;
    }

    if (header.codec != static_cast<uint8_t>(protocol::VideoCodec::H265) &&
        header.codec != static_cast<uint8_t>(protocol::VideoCodec::H264))
    {
        ++stats_.unsupportedCodec;
        return;
    }
    if (header.totalPackets == 0 || header.totalPackets > kMaxPacketsPerUnit)
    {
        ++stats_.malformed;
        return;
    }

    const bool matchesPending = pending_.active && header.frameIndex == pending_.frameIndex &&
                                header.totalPackets == pending_.totalPackets;

    if (header.flags & protocol::VIDEO_FLAG_FEC)
    {
        if (!matchesPending)
        {
            if (IsOlderFrame(header.frameIndex) ||
                IsFinishedKey(header.frameIndex, header.totalPackets))
            {
                // Normal: parity trailing a unit that already completed. Never let it start a
                // unit, or a single-packet NAL could be "recovered" from it a second time.
                ++stats_.lateParity;
                return;
            }
            // Parity can arrive before any data of its unit (reordering): it starts the unit.
            Finish(receiveTimeNs);
            Start(header);
        }
        const uint32_t group = header.packetIndex;
        if (group >= pending_.groupCount || pending_.parityReceived[group])
        {
            ++stats_.duplicates;
            return;
        }
        uint8_t* slot = pending_.parity.data() + static_cast<size_t>(group) * kSlot;
        std::memcpy(slot, payload, payloadSize);
        if (payloadSize < kSlot)
        {
            std::memset(slot + payloadSize, 0, kSlot - payloadSize);
        }
        pending_.parityReceived[group] = 1;
        pending_.parityLastSize[group] = header.fecGroupLastPacketPayloadSize;
        ++pending_.parityCount;
        // Worth trying once the remaining gaps could all be single losses in distinct groups.
        if (pending_.totalPackets - pending_.receivedPackets <= pending_.groupCount &&
            TryFecRecovery())
        {
            Deliver(receiveTimeNs);
        }
        return;
    }

    if (header.packetIndex >= header.totalPackets)
    {
        ++stats_.malformed;
        return;
    }

    if (!matchesPending)
    {
        if (IsOlderFrame(header.frameIndex) ||
            IsDuplicateOfFinished(header, payload, payloadSize))
        {
            ++stats_.stale;
            return;
        }
        Finish(receiveTimeNs); // previous unit: deliver (maybe via FEC) or report the loss
        Start(header);
    }

    if (pending_.received[header.packetIndex])
    {
        const uint8_t* stored =
            pending_.data.data() + static_cast<size_t>(header.packetIndex) * kSlot;
        if (pending_.sizes[header.packetIndex] == payloadSize &&
            std::memcmp(stored, payload, payloadSize) == 0)
        {
            ++stats_.duplicates;
            return;
        }
        // Same (frameIndex, totalPackets) but different bytes: another NAL unit of this frame
        // started while the previous one was incomplete. Never mix them.
        ++stats_.collisions;
        Abandon();
        Start(header);
    }
    std::memcpy(pending_.data.data() + static_cast<size_t>(header.packetIndex) * kSlot, payload,
                payloadSize);
    pending_.received[header.packetIndex] = 1;
    pending_.sizes[header.packetIndex] = static_cast<uint16_t>(payloadSize);
    ++pending_.receivedPackets;
    if (pending_.receivedPackets == pending_.totalPackets)
    {
        Deliver(receiveTimeNs);
        return;
    }
    // Recover as soon as every remaining gap could be a single loss in its own group, instead of
    // waiting for the next unit (the slice is the last NAL of a frame, so waiting costs a frame).
    if (pending_.parityCount > 0 &&
        pending_.totalPackets - pending_.receivedPackets <= pending_.groupCount &&
        TryFecRecovery())
    {
        Deliver(receiveTimeNs);
    }
}

void VideoReassembler::Flush(int64_t receiveTimeNs) { Finish(receiveTimeNs); }

} // namespace oxr::frame
