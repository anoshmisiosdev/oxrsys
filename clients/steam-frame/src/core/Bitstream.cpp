// SPDX-License-Identifier: MPL-2.0

#include "Bitstream.h"

#include <utility>

namespace oxr::frame
{
namespace
{
// Returns the index of the byte after the next start code at or after `from`, or `size` if none.
// `startCodeBegin` receives the index of the first byte of that start code (including a leading
// zero of a 4-byte code).
size_t FindStartCode(const uint8_t* data, size_t size, size_t from, size_t* startCodeBegin)
{
    for (size_t i = from; i + 3 <= size; ++i)
    {
        if (data[i] == 0 && data[i + 1] == 0 && data[i + 2] == 1)
        {
            size_t begin = i;
            if (begin > from && data[begin - 1] == 0)
            {
                --begin;
            }
            *startCodeBegin = begin;
            return i + 3;
        }
    }
    *startCodeBegin = size;
    return size;
}
} // namespace

NalInfo ClassifyNal(const uint8_t* payload, size_t size, StreamCodec codec)
{
    NalInfo info;
    info.size = size;
    if (!payload || size == 0)
    {
        return info;
    }
    if (codec == StreamCodec::H265)
    {
        if (size < 2)
        {
            return info;
        }
        info.type = static_cast<uint8_t>((payload[0] >> 1) & 0x3f);
        info.isVcl = info.type <= 31;
        info.isIrap = info.type >= 16 && info.type <= 23;
        info.isParameterSet = info.type >= 32 && info.type <= 34;
        // Reserved VCL types (10-15, 22-31) carry no slice we can decode; treat them as VCL so they
        // still end the unit, but never as the first slice of a picture we can show.
        if (info.isVcl && size >= 3)
        {
            info.firstSliceOfPicture = (payload[2] & 0x80) != 0;
        }
    }
    else
    {
        info.type = static_cast<uint8_t>(payload[0] & 0x1f);
        info.isVcl = info.type >= 1 && info.type <= 5;
        info.isIrap = info.type == 5;
        info.isParameterSet = info.type == 7 || info.type == 8;
        if (info.isVcl && size >= 2)
        {
            // first_mb_in_slice is ue(v); value 0 is coded as a single '1' bit.
            info.firstSliceOfPicture = (payload[1] & 0x80) != 0;
        }
    }
    return info;
}

std::vector<NalInfo> SplitAnnexB(const uint8_t* data, size_t size, StreamCodec codec)
{
    std::vector<NalInfo> nals;
    if (!data || size < 3)
    {
        return nals;
    }
    size_t ignored = 0;
    size_t payloadStart = FindStartCode(data, size, 0, &ignored);
    while (payloadStart < size)
    {
        size_t nextBegin = size;
        const size_t nextPayload = FindStartCode(data, size, payloadStart, &nextBegin);
        size_t end = nextBegin;
        while (end > payloadStart && data[end - 1] == 0)
        {
            --end; // trailing_zero_8bits
        }
        if (end > payloadStart)
        {
            NalInfo info = ClassifyNal(data + payloadStart, end - payloadStart, codec);
            info.offset = payloadStart;
            nals.push_back(info);
        }
        payloadStart = nextPayload;
    }
    return nals;
}

AccessUnitAssembler::AccessUnitAssembler(Sink sink, size_t maxUnitBytes)
    : sink_(std::move(sink)), maxUnitBytes_(maxUnitBytes)
{
}

void AccessUnitAssembler::Reset()
{
    if (havePending_ && !pending_.data.empty())
    {
        ++stats_.droppedOrphans;
    }
    pending_ = AccessUnit{};
    havePending_ = false;
    haveLastPicture_ = false;
}

void AccessUnitAssembler::AppendNal(const uint8_t* payload, size_t size)
{
    static const uint8_t kStartCode[4] = {0, 0, 0, 1};
    pending_.data.insert(pending_.data.end(), kStartCode, kStartCode + 4);
    pending_.data.insert(pending_.data.end(), payload, payload + size);
}

void AccessUnitAssembler::Emit()
{
    ++stats_.unitsEmitted;
    AccessUnit unit = std::move(pending_);
    pending_ = AccessUnit{};
    havePending_ = false;
    if (sink_)
    {
        sink_(std::move(unit));
    }
}

void AccessUnitAssembler::Push(const uint8_t* data, size_t size, uint32_t frameIndex,
                               int64_t presentationTimeNs, int64_t receiveTimeNs,
                               StreamCodec codec, bool keyframeFlag)
{
    (void)keyframeFlag; // NAL types are authoritative; the transport flag only marks whole frames
    ++stats_.nalsIn;
    if (!data || size == 0)
    {
        ++stats_.droppedMalformed;
        return;
    }

    std::vector<NalInfo> nals;
    const bool hasStartCode = size >= 3 && data[0] == 0 && data[1] == 0 &&
                              (data[2] == 1 || (size >= 4 && data[2] == 0 && data[3] == 1));
    if (hasStartCode)
    {
        nals = SplitAnnexB(data, size, codec);
    }
    else
    {
        NalInfo info = ClassifyNal(data, size, codec);
        info.offset = 0;
        nals.push_back(info);
    }
    if (nals.empty())
    {
        ++stats_.droppedMalformed;
        return;
    }

    if (havePending_ && pending_.codec != codec)
    {
        ++stats_.codecSwitches;
        Reset();
    }
    if (haveLastPicture_ && lastPictureCodec_ != codec)
    {
        haveLastPicture_ = false;
    }

    for (const NalInfo& nal : nals)
    {
        const uint8_t* payload = data + nal.offset;
        if (nal.size == 0)
        {
            continue;
        }
        if (pending_.data.size() + nal.size + 4 > maxUnitBytes_)
        {
            // Unbounded growth guard (e.g. endless parameter sets with every slice lost).
            if (havePending_)
            {
                ++stats_.droppedOrphans;
            }
            pending_ = AccessUnit{};
            havePending_ = false;
            if (nal.size + 4 > maxUnitBytes_)
            {
                ++stats_.droppedMalformed;
                continue;
            }
        }

        if (havePending_ && pending_.frameIndex != frameIndex)
        {
            // Parameter sets / SEI whose slice was lost. The host repeats parameter sets with every
            // keyframe, so carrying stale ones into another frame only duplicates them.
            ++stats_.droppedOrphans;
            pending_ = AccessUnit{};
            havePending_ = false;
        }
        if (!havePending_)
        {
            pending_.codec = codec;
            havePending_ = true;
        }
        pending_.frameIndex = frameIndex;
        pending_.presentationTimeNs = presentationTimeNs;
        pending_.receiveTimeNs = receiveTimeNs;
        AppendNal(payload, nal.size);

        if (!nal.isVcl)
        {
            pending_.hasParameterSets |= nal.isParameterSet;
            if (nal.isParameterSet)
            {
                const uint8_t vpsType = codec == StreamCodec::H265 ? 32 : 0xff;
                const uint8_t spsType = codec == StreamCodec::H265 ? 33 : 7;
                if (nal.type == vpsType)
                {
                    pending_.parameterSetMask |= 1;
                }
                else if (nal.type == spsType)
                {
                    pending_.parameterSetMask |= 2;
                }
                else
                {
                    pending_.parameterSetMask |= 4;
                }
            }
            continue;
        }

        if (nal.isIrap)
        {
            const uint8_t required = codec == StreamCodec::H265 ? 7 : 6;
            if ((pending_.parameterSetMask & required) == required)
            {
                pending_.keyframe = true;
            }
            else
            {
                pending_.irapMissingParameterSets = true;
            }
        }
        const bool continuation = !nal.firstSliceOfPicture && haveLastPicture_ &&
                                  lastPictureFrameIndex_ == frameIndex &&
                                  lastPictureCodec_ == codec;
        if (continuation)
        {
            pending_.continuationSlice = true;
            ++stats_.continuationSlices;
        }
        haveLastPicture_ = true;
        lastPictureFrameIndex_ = frameIndex;
        lastPictureCodec_ = codec;
        Emit();
    }
}

} // namespace oxr::frame
