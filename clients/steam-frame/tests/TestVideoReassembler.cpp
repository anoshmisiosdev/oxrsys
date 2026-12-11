// SPDX-License-Identifier: MPL-2.0

#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>

#include <map>
#include <set>

#include "TestHelpers.h"
#include "core/VideoReassembler.h"

using namespace oxr::frame;
using namespace oxr::frame::test;
namespace protocol = oxr::protocol;

namespace
{
struct Delivered
{
    Bytes data;
    uint32_t frameIndex;
    int64_t pts;
    uint8_t flags;
    uint8_t codec;
    bool fec;
};

struct Harness
{
    std::vector<Delivered> nals;
    std::vector<ReceivedRenderPose> poses;
    std::vector<std::pair<uint32_t, uint32_t>> losses; // (frame, total)
    VideoReassembler reassembler{
        [this](const ReassembledNal& nal) {
            nals.push_back({Bytes(nal.data, nal.data + nal.size), nal.frameIndex,
                            nal.presentationTimeNs, nal.flags, nal.codec, nal.recoveredWithFec});
        },
        [this](const ReceivedRenderPose& pose) { poses.push_back(pose); },
        [this](uint32_t frame, uint32_t, uint32_t total) { losses.emplace_back(frame, total); }};

    void Send(const Datagram& d, int64_t now = 0) { reassembler.OnDatagram(d.bytes.data(), d.bytes.size(), now); }
    void Send(const Bytes& b, int64_t now = 0) { reassembler.OnDatagram(b.data(), b.size(), now); }
    void SendAll(const std::vector<Datagram>& ds)
    {
        for (const auto& d : ds)
        {
            Send(d);
        }
    }
};

std::vector<Datagram> Without(const std::vector<Datagram>& ds, std::set<uint16_t> dataIndices,
                              std::set<uint16_t> parityGroups = {})
{
    std::vector<Datagram> out;
    for (const auto& d : ds)
    {
        if (d.isParity ? parityGroups.count(d.packetIndex) : dataIndices.count(d.packetIndex))
        {
            continue;
        }
        out.push_back(d);
    }
    return out;
}

constexpr uint8_t kHevc = 0;
constexpr uint8_t kAvc = 1;
} // namespace

TEST_CASE("Reassembler delivers single- and multi-packet NAL units intact", "[reassembler]")
{
    const size_t size = GENERATE(1, 100, 1399, 1400, 1401, 2800, 13999, 14000, 14001, 50000);
    std::mt19937 rng(static_cast<unsigned>(size));
    const Bytes nal = RandomBytes(rng, size);
    Harness h;
    h.SendAll(Packetize(nal, 42, kHevc, true, 123456789));
    REQUIRE(h.nals.size() == 1);
    CHECK(h.nals[0].data == nal);
    CHECK(h.nals[0].frameIndex == 42);
    CHECK(h.nals[0].pts == 123456789);
    CHECK((h.nals[0].flags & protocol::VIDEO_FLAG_KEYFRAME) != 0);
    CHECK((h.nals[0].flags & protocol::VIDEO_FLAG_FEC) == 0);
    CHECK_FALSE(h.nals[0].fec);
    CHECK(h.losses.empty());
    CHECK_FALSE(h.reassembler.HasPendingUnit());
}

TEST_CASE("Reassembler tolerates any packet order within a unit", "[reassembler]")
{
    std::mt19937 rng(7);
    const Bytes nal = RandomBytes(rng, 30000);
    auto datagrams = Packetize(nal, 1, kHevc, false, 0);
    for (int round = 0; round < 50; ++round)
    {
        std::shuffle(datagrams.begin(), datagrams.end(), rng);
        Harness h;
        h.SendAll(datagrams);
        REQUIRE(h.nals.size() == 1);
        CHECK(h.nals[0].data == nal);
    }
}

TEST_CASE("FEC recovers exactly one lost packet per group, including a short last packet",
          "[reassembler][fec]")
{
    std::mt19937 rng(11);
    const Bytes nal = RandomBytes(rng, 25 * 1400 + 377); // 26 packets: groups of 10, 10, 6
    const auto datagrams = Packetize(nal, 9, kHevc, true, 5);
    // lose one packet in every group, the last one being the short final packet (index 25)
    Harness h;
    h.SendAll(Without(datagrams, {3, 17, 25}));
    REQUIRE(h.nals.size() == 1);
    CHECK(h.nals[0].data == nal);
    CHECK(h.nals[0].fec);
    CHECK(h.reassembler.GetStats().fecRecoveredPackets == 3);
}

TEST_CASE("Two losses in one group cannot be recovered and are reported as a loss",
          "[reassembler][fec]")
{
    std::mt19937 rng(12);
    const Bytes nal = RandomBytes(rng, 12 * 1400);
    Harness h;
    h.SendAll(Without(Packetize(nal, 3, kHevc, false, 0), {1, 2}));
    CHECK(h.nals.empty());
    // the loss is only known once the next unit starts
    h.SendAll(Packetize(RandomBytes(rng, 100), 4, kHevc, false, 0));
    CHECK(h.nals.size() == 1);
    REQUIRE(h.losses.size() == 1);
    CHECK(h.losses[0].first == 3);
    CHECK(h.reassembler.GetStats().unitsDropped == 1);
}

TEST_CASE("Losing both a packet and its parity drops the unit", "[reassembler][fec]")
{
    std::mt19937 rng(13);
    const Bytes nal = RandomBytes(rng, 5 * 1400);
    Harness h;
    h.SendAll(Without(Packetize(nal, 3, kHevc, false, 0), {4}, {0}));
    h.reassembler.Reset();
    CHECK(h.nals.empty());
    CHECK(h.losses.size() == 1);
}

TEST_CASE("Duplicate packets and duplicate parity are ignored", "[reassembler]")
{
    std::mt19937 rng(14);
    const Bytes nal = RandomBytes(rng, 4000);
    auto datagrams = Packetize(nal, 1, kHevc, false, 0);
    Harness h;
    h.Send(datagrams[0]);
    h.Send(datagrams[0]);
    h.SendAll(datagrams);
    REQUIRE(h.nals.size() == 1);
    CHECK(h.nals[0].data == nal);
    CHECK(h.reassembler.GetStats().duplicates >= 1);
    // a full late replay of the finished unit is stale, not a second delivery
    h.SendAll(datagrams);
    CHECK(h.nals.size() == 1);
}

TEST_CASE("Regression: a larger NAL of the same frame after an incomplete one cannot overflow",
          "[reassembler][regression]")
{
    // Android's receiver keyed units on frameIndex alone; NAL B (8 packets) following an
    // incomplete NAL A (3 packets) of the same frame wrote past A's 3-slot buffers.
    std::mt19937 rng(15);
    const Bytes a = RandomBytes(rng, 3 * 1400);
    const Bytes b = RandomBytes(rng, 8 * 1400);
    Harness h;
    h.SendAll(Without(Packetize(a, 100, kHevc, true, 0, false), {1})); // A incomplete, no FEC
    h.SendAll(Packetize(b, 100, kHevc, true, 0));
    REQUIRE(h.nals.size() == 1);
    CHECK(h.nals[0].data == b);
    REQUIRE(h.losses.size() == 1);
    CHECK(h.losses[0] == std::make_pair(100u, 3u));
}

TEST_CASE("Regression: the packet that triggers FEC recovery of the previous unit is kept",
          "[reassembler][regression]")
{
    std::mt19937 rng(16);
    const Bytes a = RandomBytes(rng, 5 * 1400);
    const Bytes b = RandomBytes(rng, 3 * 1400);
    auto aPackets = Packetize(a, 1, kHevc, false, 0); // data 0..4, then parity
    REQUIRE(aPackets[5].isParity);
    // Order chosen so no early recovery attempt can succeed: parity first (4 gaps), then the last
    // data packet (still 3 gaps), then the rest except packet 2. Only B's first packet ends A.
    Harness h;
    h.Send(aPackets[5]);
    h.Send(aPackets[4]);
    h.Send(aPackets[0]);
    h.Send(aPackets[1]);
    h.Send(aPackets[3]); // A is recovered as soon as its last gap becomes recoverable
    auto bPackets = Packetize(b, 2, kHevc, false, 0);
    h.Send(bPackets[0]); // must count for B whatever happened to A
    REQUIRE(h.nals.size() == 1);
    CHECK(h.nals[0].data == a);
    CHECK(h.nals[0].fec);
    for (size_t i = 1; i < bPackets.size(); ++i)
    {
        h.Send(bPackets[i]);
    }
    REQUIRE(h.nals.size() == 2);
    CHECK(h.nals[1].data == b);
    CHECK(h.losses.empty());
}

TEST_CASE("Regression: next unit's first packet finishing the previous via FEC is not lost",
          "[reassembler][regression]")
{
    std::mt19937 rng(17);
    const Bytes a = RandomBytes(rng, 3 * 1400);
    const Bytes b = RandomBytes(rng, 2 * 1400);
    auto aPackets = Packetize(a, 1, kHevc, false, 0);
    // A: data 0, parity, data 2 (data 1 lost). Parity arrives while 2 packets are still missing,
    // so FEC is attempted only when B's first packet arrives.
    Harness h;
    h.Send(aPackets[0]);
    h.Send(aPackets[3]); // parity (group 0 of 3 packets: data 0,1,2 then parity)
    REQUIRE(aPackets[3].isParity);
    h.Send(aPackets[2]);
    CHECK(h.nals.size() == 1); // FEC completes once parity + 2 of 3 are present
    auto bPackets = Packetize(b, 2, kHevc, false, 0);
    h.SendAll(bPackets);
    REQUIRE(h.nals.size() == 2);
    CHECK(h.nals[1].data == b);
}

TEST_CASE("Parity for a different NAL of the same frame is never applied", "[reassembler][regression]")
{
    std::mt19937 rng(18);
    const Bytes a = RandomBytes(rng, 4 * 1400);
    const Bytes b = RandomBytes(rng, 6 * 1400);
    auto aPackets = Packetize(a, 5, kHevc, false, 0);
    auto bPackets = Packetize(b, 5, kHevc, false, 0);
    Harness h;
    h.SendAll(aPackets);
    REQUIRE(h.nals.size() == 1);
    // B misses packet 0; A's parity replayed late must not "recover" it with A's bytes.
    auto bData = Without(bPackets, {0}, {0});
    h.Send(bData[0]);
    h.Send(aPackets.back()); // A's parity (totalPackets 4) during B (totalPackets 6)
    for (size_t i = 1; i < bData.size(); ++i)
    {
        h.Send(bData[i]);
    }
    h.reassembler.Reset();
    CHECK(h.nals.size() == 1);
    CHECK(h.losses.size() == 1);
}

TEST_CASE("Packets of an older frame do not disturb the unit in progress", "[reassembler]")
{
    std::mt19937 rng(19);
    const Bytes older = RandomBytes(rng, 3 * 1400);
    const Bytes current = RandomBytes(rng, 4 * 1400);
    auto oldPackets = Packetize(older, 10, kHevc, false, 0);
    auto newPackets = Packetize(current, 11, kHevc, false, 0);
    Harness h;
    h.Send(newPackets[0]);
    h.Send(newPackets[1]);
    h.Send(oldPackets[0]); // late straggler from frame 10
    for (size_t i = 2; i < newPackets.size(); ++i)
    {
        h.Send(newPackets[i]);
    }
    REQUIRE(h.nals.size() == 1);
    CHECK(h.nals[0].data == current);
    CHECK(h.reassembler.GetStats().stale >= 1);
}

TEST_CASE("Frame index wrap-around is treated as newer", "[reassembler]")
{
    std::mt19937 rng(20);
    Harness h;
    h.SendAll(Packetize(RandomBytes(rng, 2000), 0xFFFFFFFEu, kHevc, false, 0));
    h.SendAll(Packetize(RandomBytes(rng, 2000), 0xFFFFFFFFu, kHevc, false, 0));
    h.SendAll(Packetize(RandomBytes(rng, 2000), 0u, kHevc, false, 0));
    h.SendAll(Packetize(RandomBytes(rng, 2000), 1u, kHevc, false, 0));
    CHECK(h.nals.size() == 4);
    CHECK(h.reassembler.GetStats().stale == 0);
    CHECK(h.losses.empty());
}

TEST_CASE("Malformed datagrams are rejected without side effects", "[reassembler][robustness]")
{
    Harness h;
    const Bytes tiny(10, 0x01);
    h.Send(tiny);
    CHECK(h.reassembler.GetStats().malformed == 1);

    protocol::VideoPacketHeader header{};
    header.codec = kHevc;
    header.payloadSize = 10;
    Bytes zeroTotal(sizeof(header) + 10, 0x5A);
    header.totalPackets = 0;
    std::memcpy(zeroTotal.data(), &header, sizeof(header));
    h.Send(zeroTotal);

    header.totalPackets = 65535; // > 16 MiB of payload
    std::memcpy(zeroTotal.data(), &header, sizeof(header));
    h.Send(zeroTotal);

    header.totalPackets = 3;
    header.packetIndex = 3; // out of range
    std::memcpy(zeroTotal.data(), &header, sizeof(header));
    h.Send(zeroTotal);

    header.packetIndex = 0;
    header.codec = 2; // AV1: not supported
    std::memcpy(zeroTotal.data(), &header, sizeof(header));
    h.Send(zeroTotal);

    CHECK(h.nals.empty());
    CHECK(h.reassembler.GetStats().malformed == 4);
    CHECK(h.reassembler.GetStats().unsupportedCodec == 1);
    CHECK_FALSE(h.reassembler.HasPendingUnit());
}

TEST_CASE("Payload size is bounded by the datagram, the header and the slot", "[reassembler][robustness]")
{
    // header claims 1400 bytes but the datagram carries only 50
    protocol::VideoPacketHeader header{};
    header.frameIndex = 1;
    header.totalPackets = 1;
    header.payloadSize = 1400;
    header.codec = kAvc;
    Bytes datagram(sizeof(header) + 50, 0x77);
    std::memcpy(datagram.data(), &header, sizeof(header));
    Harness h;
    h.Send(datagram);
    REQUIRE(h.nals.size() == 1);
    CHECK(h.nals[0].data.size() == 50);

    // datagram longer than the header says: extra bytes are ignored
    header.frameIndex = 2;
    header.payloadSize = 20;
    Bytes longer(sizeof(header) + 2000, 0x66);
    std::memcpy(longer.data(), &header, sizeof(header));
    h.Send(longer);
    REQUIRE(h.nals.size() == 2);
    CHECK(h.nals[1].data.size() == 20);
}

TEST_CASE("Render pose datagrams are parsed and short ones rejected", "[reassembler]")
{
    const float position[3] = {0.1f, 1.6f, -0.2f};
    const float orientation[4] = {0.0f, 0.7071f, 0.0f, 0.7071f};
    Harness h;
    h.Send(RenderPoseDatagram(77, 999000, position, orientation));
    REQUIRE(h.poses.size() == 1);
    CHECK(h.poses[0].frameIndex == 77);
    CHECK(h.poses[0].presentationTimeNs == 999000);
    CHECK(h.poses[0].position[1] == 1.6f);
    CHECK(h.poses[0].orientation[3] == 0.7071f);

    Bytes shortPose = RenderPoseDatagram(78, 0, position, orientation);
    shortPose.resize(shortPose.size() - 4);
    h.Send(shortPose);
    CHECK(h.poses.size() == 1);
    CHECK(h.nals.empty());
}

TEST_CASE("Property: random NAL sizes, shuffling and at most one loss per group always deliver",
          "[reassembler][property]")
{
    std::mt19937 rng(2026);
    std::uniform_int_distribution<size_t> sizeDist(1, 60000);
    for (int iteration = 0; iteration < 300; ++iteration)
    {
        const Bytes nal = RandomBytes(rng, sizeDist(rng));
        auto datagrams = Packetize(nal, static_cast<uint32_t>(iteration), kHevc, iteration % 7 == 0, iteration);
        // drop one random data packet in random groups
        std::map<uint32_t, std::vector<uint16_t>> groups;
        for (const auto& d : datagrams)
        {
            if (!d.isParity)
            {
                groups[d.packetIndex / protocol::FEC_GROUP_SIZE].push_back(d.packetIndex);
            }
        }
        std::set<uint16_t> drop;
        for (auto& [group, members] : groups)
        {
            if (rng() % 2)
            {
                drop.insert(members[rng() % members.size()]);
            }
        }
        auto sent = Without(datagrams, drop);
        // shuffle data while keeping each group's parity after at least one of its packets is fine
        std::shuffle(sent.begin(), sent.end(), rng);
        Harness h;
        h.SendAll(sent);
        h.reassembler.Flush(0); // as if the next unit had started
        INFO("iteration " << iteration << " size " << nal.size() << " dropped " << drop.size());
        REQUIRE(h.nals.size() == 1);
        CHECK(h.nals[0].data == nal);
        CHECK(h.losses.empty());
    }
}

TEST_CASE("Property: a long realistic stream with loss never delivers corrupted bytes",
          "[reassembler][property]")
{
    // The host's frames: optional small parameter sets / SEI (one packet each), then one slice.
    // Every delivered unit must be byte-identical to one that was sent; losses only cost units.
    std::mt19937 rng(99);
    std::map<std::pair<uint32_t, size_t>, Bytes> sentUnits;
    Harness h;
    int sentCount = 0;
    for (uint32_t frame = 1000; frame < 1600; ++frame)
    {
        std::vector<Bytes> nals;
        const int params = (frame % 30 == 0) ? 3 : static_cast<int>(rng() % 2);
        for (int i = 0; i < params; ++i)
        {
            nals.push_back(RandomBytes(rng, 1 + rng() % 1400));
        }
        nals.push_back(RandomBytes(rng, 1 + rng() % 40000));
        for (const Bytes& nal : nals)
        {
            sentUnits[{frame, nal.size()}] = nal;
            ++sentCount;
            for (const auto& d : Packetize(nal, frame, kHevc, false, frame))
            {
                if (rng() % 100 >= 4) // 4% random loss, sometimes two in a group
                {
                    h.Send(d);
                }
            }
        }
    }
    h.reassembler.Flush(0);
    size_t corrupted = 0;
    for (const auto& delivered : h.nals)
    {
        auto it = sentUnits.find({delivered.frameIndex, delivered.data.size()});
        if (it == sentUnits.end() || it->second != delivered.data)
        {
            ++corrupted;
        }
    }
    CHECK(corrupted == 0);
    const auto& stats = h.reassembler.GetStats();
    // a unit whose every packet (data and parity) was lost never starts, so it is not counted
    CHECK(stats.unitsDelivered + stats.unitsDropped <= static_cast<uint64_t>(sentCount));
    CHECK(stats.unitsDelivered > static_cast<uint64_t>(sentCount) * 3 / 4);
    CHECK(stats.collisions == 0);
}

TEST_CASE("Two equal-length NAL units of one frame are not mixed when the first is incomplete",
          "[reassembler][regression]")
{
    // Not produced by the real host (one slice per frame), but must never corrupt: the first
    // packet of B lands on a slot A already filled with different bytes, which ends A.
    std::mt19937 rng(21);
    const Bytes a = RandomBytes(rng, 3 * 1400);
    const Bytes b = RandomBytes(rng, 3 * 1400);
    Harness h;
    h.SendAll(Without(Packetize(a, 8, kHevc, false, 0, false), {1}));
    h.SendAll(Packetize(b, 8, kHevc, false, 0, false));
    REQUIRE(h.nals.size() == 1);
    const bool deliveredB = h.nals[0].data == b;
    CHECK(deliveredB);
    CHECK(h.losses.size() == 1);
    CHECK(h.reassembler.GetStats().collisions == 1);
}

TEST_CASE("Parity arriving before any data of its unit still recovers a loss", "[reassembler][fec]")
{
    std::mt19937 rng(22);
    const Bytes nal = RandomBytes(rng, 2306);
    auto datagrams = Packetize(nal, 4, kHevc, false, 0); // data 0, data 1, parity
    Harness h;
    h.Send(datagrams[2]);
    h.Send(datagrams[1]); // data 0 lost
    REQUIRE(h.nals.size() == 1);
    const bool same = h.nals[0].data == nal;
    CHECK(same);

    // a single-packet unit can be rebuilt from its parity alone
    const Bytes tiny = RandomBytes(rng, 300);
    auto tinyDatagrams = Packetize(tiny, 5, kHevc, false, 0);
    Harness h2;
    h2.Send(tinyDatagrams[1]);
    h2.reassembler.Flush(0);
    REQUIRE(h2.nals.size() == 1);
    const bool sameTiny = h2.nals[0].data == tiny;
    CHECK(sameTiny);
}

TEST_CASE("Property: random bytes never crash the reassembler", "[reassembler][robustness]")
{
    std::mt19937 rng(4242);
    Harness h;
    for (int i = 0; i < 20000; ++i)
    {
        Bytes datagram = RandomBytes(rng, rng() % 1500);
        if (datagram.size() >= sizeof(protocol::VideoPacketHeader) && rng() % 2)
        {
            // make the header plausible so deeper paths run
            protocol::VideoPacketHeader header{};
            header.frameIndex = rng() % 8;
            header.totalPackets = static_cast<uint16_t>(1 + rng() % 30);
            header.packetIndex = static_cast<uint16_t>(rng() % 32);
            header.payloadSize = static_cast<uint16_t>(rng() % 1500);
            header.flags = static_cast<uint8_t>(rng());
            header.codec = static_cast<uint8_t>(rng() % 3);
            header.fecGroupLastPacketPayloadSize = static_cast<uint16_t>(rng() % 2000);
            std::memcpy(datagram.data(), &header, sizeof(header));
        }
        h.Send(datagram);
    }
    for (const auto& delivered : h.nals)
    {
        CHECK(delivered.data.size() <= 30u * protocol::MAX_PACKET_PAYLOAD);
    }
}
