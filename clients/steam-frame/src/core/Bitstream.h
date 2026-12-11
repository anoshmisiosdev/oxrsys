// SPDX-License-Identifier: MPL-2.0
//
// Annex-B helpers and the access-unit assembler. The OXRSys host sends every NAL unit of an encoded
// frame separately (parameter sets first, then the slice), all sharing one frameIndex. Hardware
// decoders without V4L2_FMT_FLAG_CONTINUOUS_BYTESTREAM need exactly one picture per buffer, so the
// NAL units are joined back into access units here.

#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>
#include <vector>

namespace oxr::frame
{

enum class StreamCodec : uint8_t
{
    H265 = 0, // matches protocol::VideoCodec
    H264 = 1,
};

struct NalInfo
{
    size_t offset = 0;      // of the first payload byte (after the start code)
    size_t size = 0;        // payload bytes (excluding the start code)
    uint8_t type = 0;       // nal_unit_type
    bool isVcl = false;     // carries slice data
    bool isIrap = false;    // IDR / CRA / BLA (H.265) or IDR (H.264)
    bool isParameterSet = false;
    bool firstSliceOfPicture = false; // VCL only: first_slice_segment_in_pic_flag / first_mb == 0
};

// Splits an Annex-B buffer (3- or 4-byte start codes) into NAL units. Bytes before the first start
// code are ignored. Returns an empty list when no start code is present.
std::vector<NalInfo> SplitAnnexB(const uint8_t* data, size_t size, StreamCodec codec);

// Classifies a single NAL payload (no start code).
NalInfo ClassifyNal(const uint8_t* payload, size_t size, StreamCodec codec);

struct AccessUnit
{
    std::vector<uint8_t> data; // Annex-B, every NAL with a 4-byte start code
    uint32_t frameIndex = 0;
    int64_t presentationTimeNs = 0;
    int64_t receiveTimeNs = 0; // of the last NAL that completed the unit
    StreamCodec codec = StreamCodec::H265;
    // Contains an IRAP picture together with every parameter set it needs (VPS+SPS+PPS for H.265,
    // SPS+PPS for H.264) and is thus decodable on its own. The host sends them with every keyframe,
    // so a keyframe missing one lost a whole NAL unit in transit.
    bool keyframe = false;
    bool irapMissingParameterSets = false;
    bool hasParameterSets = false;
    uint8_t parameterSetMask = 0; // bit 0 VPS, bit 1 SPS, bit 2 PPS
    bool continuationSlice = false; // a later slice of a picture already emitted (multi-slice)
};

struct AssemblerStats
{
    uint64_t unitsEmitted = 0;
    uint64_t nalsIn = 0;
    uint64_t droppedOrphans = 0;        // non-VCL data discarded (oversize / codec switch)
    uint64_t droppedMalformed = 0;      // empty / no recognizable NAL
    uint64_t continuationSlices = 0;
    uint64_t codecSwitches = 0;
};

class AccessUnitAssembler
{
public:
    using Sink = std::function<void(AccessUnit&& unit)>;

    explicit AccessUnitAssembler(Sink sink, size_t maxUnitBytes = 16u * 1024u * 1024u);

    // Feeds one received NAL unit (normally with a start code; a bare payload is accepted too).
    // `keyframeFlag` is the transport's VIDEO_FLAG_KEYFRAME.
    void Push(const uint8_t* data, size_t size, uint32_t frameIndex, int64_t presentationTimeNs,
              int64_t receiveTimeNs, StreamCodec codec, bool keyframeFlag);

    // Drops buffered non-VCL data (reconnect / decoder reset).
    void Reset();

    size_t PendingBytes() const { return pending_.data.size(); }
    const AssemblerStats& GetStats() const { return stats_; }

private:
    void AppendNal(const uint8_t* payload, size_t size);
    void Emit();

    Sink sink_;
    size_t maxUnitBytes_;
    AccessUnit pending_;
    bool havePending_ = false;
    // Last emitted picture, to recognize continuation slices.
    bool haveLastPicture_ = false;
    uint32_t lastPictureFrameIndex_ = 0;
    StreamCodec lastPictureCodec_ = StreamCodec::H265;
    AssemblerStats stats_;
};

} // namespace oxr::frame
