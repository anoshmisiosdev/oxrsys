// SPDX-License-Identifier: MPL-2.0
//
// Rebuilds NAL units from OXRSys UDP video datagrams (VideoPacketHeader + up to 1400 bytes), with
// one-loss-per-group XOR FEC recovery. Render-pose datagrams are diverted to their own sink.
//
// Differences from the Android client's receiver (each one is a crash or corruption there):
//  * A unit is identified by (frameIndex, totalPackets), not frameIndex alone. The host sends every
//    NAL of a frame under one frameIndex; keying on frameIndex alone let a later, larger NAL write
//    past an incomplete smaller one.
//  * FEC parity is applied only to the unit with the same (frameIndex, totalPackets).
//  * When recovering the previous unit is triggered by the next unit's first packet, that packet is
//    still processed afterwards instead of being lost.
//  * Packets of older frames (reordering, late retransmits) are ignored instead of discarding the
//    unit in progress.
//  * Parity may arrive before any data of its unit; it starts the unit instead of being dropped.
//  * A packet whose slot already holds different bytes ends the unit instead of mixing two NALs.
//  * totalPackets and payload sizes are bounded.

#pragma once

#include <oxrsys/protocol/Protocol.h>

#include <cstddef>
#include <cstdint>
#include <functional>
#include <vector>

namespace oxr::frame
{

struct ReceivedRenderPose
{
    uint32_t frameIndex = 0;
    int64_t presentationTimeNs = 0;
    float position[3] = {0, 0, 0};
    float orientation[4] = {0, 0, 0, 1}; // x, y, z, w
};

struct ReassembledNal
{
    const uint8_t* data = nullptr;
    size_t size = 0;
    uint32_t frameIndex = 0;
    int64_t presentationTimeNs = 0;
    int64_t receiveTimeNs = 0;
    uint8_t flags = 0;
    uint8_t codec = 0;
    bool recoveredWithFec = false;
};

struct ReassemblerStats
{
    uint64_t datagrams = 0;
    uint64_t malformed = 0;
    uint64_t unsupportedCodec = 0;
    uint64_t duplicates = 0;
    uint64_t stale = 0;       // data packets of older frames or finished units
    uint64_t lateParity = 0;  // parity after its unit finished (normal)
    uint64_t collisions = 0;  // conflicting bytes for one slot: a second NAL with the same key
    uint64_t unitsDelivered = 0;
    uint64_t unitsDropped = 0;
    uint64_t fecRecoveredPackets = 0;
    uint64_t renderPoses = 0;
};

class VideoReassembler
{
public:
    using NalSink = std::function<void(const ReassembledNal& nal)>;
    using PoseSink = std::function<void(const ReceivedRenderPose& pose)>;
    // Called when an incomplete unit is abandoned (frame loss): the stream needs a keyframe.
    using LossSink = std::function<void(uint32_t frameIndex, uint32_t received, uint32_t total)>;

    // 16 MiB of payload per NAL unit.
    static constexpr uint32_t kMaxPacketsPerUnit =
        static_cast<uint32_t>((16u * 1024u * 1024u) / protocol::MAX_PACKET_PAYLOAD);

    VideoReassembler(NalSink nalSink, PoseSink poseSink, LossSink lossSink);

    void OnDatagram(const uint8_t* data, size_t size, int64_t receiveTimeNs);

    // Finishes the unit in progress now: delivers it (recovering through FEC if possible) or
    // reports it as lost.
    void Flush(int64_t receiveTimeNs);

    // Abandons the unit in progress (reports it as lost if partially received) and forgets history.
    void Reset();

    const ReassemblerStats& GetStats() const { return stats_; }
    bool HasPendingUnit() const { return pending_.active; }

private:
    struct Pending
    {
        bool active = false;
        uint32_t frameIndex = 0;
        uint32_t totalPackets = 0;
        uint32_t receivedPackets = 0;
        int64_t presentationTimeNs = 0;
        uint8_t flags = 0;
        uint8_t codec = 0;
        bool usedFec = false;
        std::vector<uint8_t> data; // totalPackets * MAX_PACKET_PAYLOAD slots
        std::vector<uint8_t> received;
        std::vector<uint16_t> sizes;
        uint32_t groupCount = 0;
        std::vector<uint8_t> parity; // groupCount * MAX_PACKET_PAYLOAD
        std::vector<uint8_t> parityReceived;
        std::vector<uint16_t> parityLastSize;
        uint32_t parityCount = 0;
    };

    void Start(const protocol::VideoPacketHeader& header);
    // Tries FEC, then delivers or drops the pending unit. Leaves pending_ inactive.
    void Finish(int64_t receiveTimeNs);
    bool TryFecRecovery();
    void Deliver(int64_t receiveTimeNs);
    bool IsOlderFrame(uint32_t frameIndex) const;
    // True when a unit with this key already finished in the newest frame.
    bool IsFinishedKey(uint32_t frameIndex, uint32_t totalPackets) const;
    // True when this data packet repeats a packet of an already finished unit.
    bool IsDuplicateOfFinished(const protocol::VideoPacketHeader& header, const uint8_t* payload,
                               size_t payloadSize) const;
    void RememberFinished();
    static uint64_t Fingerprint(const uint8_t* payload, size_t size);
    // Drops the pending unit and reports the loss.
    void Abandon();

    NalSink nalSink_;
    PoseSink poseSink_;
    LossSink lossSink_;
    Pending pending_;
    std::vector<uint8_t> compacted_;

    bool haveNewestFrame_ = false;
    uint32_t newestFrameIndex_ = 0;
    // Units delivered or dropped in the newest frame, with a fingerprint of every packet. Several
    // NAL units of one frame can share (frameIndex, totalPackets) - a keyframe's single-packet
    // VPS/SPS/PPS all do - so a repeated key alone does not make a packet a duplicate.
    struct Finished
    {
        uint32_t frameIndex = 0;
        uint32_t totalPackets = 0;
        std::vector<uint64_t> fingerprints; // 0 = packet never received
    };
    std::vector<Finished> completed_;

    ReassemblerStats stats_;
};

} // namespace oxr::frame
