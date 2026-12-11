// SPDX-License-Identifier: MPL-2.0

#include <catch2/catch_test_macros.hpp>

#include "TestHelpers.h"
#include "core/Bitstream.h"

using namespace oxr::frame;
using namespace oxr::frame::test;

namespace
{
struct Collector
{
    std::vector<AccessUnit> units;
    AccessUnitAssembler assembler{[this](AccessUnit&& unit) { units.push_back(std::move(unit)); }};

    void Push(const Bytes& nal, uint32_t frame, StreamCodec codec = StreamCodec::H265,
              int64_t pts = 1000)
    {
        assembler.Push(nal.data(), nal.size(), frame, pts, pts + 1, codec, false);
    }
};
} // namespace

TEST_CASE("SplitAnnexB handles 3- and 4-byte start codes and trailing zeros", "[bitstream]")
{
    const Bytes stream = {0, 0, 0, 1, 0x40, 0x01, 0xAA, 0, 0, // VPS + trailing zeros
                          0, 0, 1, 0x42, 0x01, 0xBB,          // SPS, 3-byte start code
                          0, 0, 0, 1, 0x26, 0x01, 0x80, 0xCC}; // IDR slice
    const auto nals = SplitAnnexB(stream.data(), stream.size(), StreamCodec::H265);
    REQUIRE(nals.size() == 3);
    CHECK(nals[0].type == 32);
    CHECK(nals[0].size == 3); // trailing zeros trimmed
    CHECK(nals[0].isParameterSet);
    CHECK(nals[1].type == 33);
    CHECK(nals[1].offset == 12);
    CHECK(nals[2].type == 19);
    CHECK(nals[2].isVcl);
    CHECK(nals[2].isIrap);
    CHECK(nals[2].firstSliceOfPicture);
}

TEST_CASE("SplitAnnexB ignores leading garbage and returns nothing without a start code",
          "[bitstream]")
{
    const Bytes garbage = {0xFF, 0xEE, 0, 0, 1, 0x02, 0x01, 0x80};
    auto nals = SplitAnnexB(garbage.data(), garbage.size(), StreamCodec::H265);
    REQUIRE(nals.size() == 1);
    CHECK(nals[0].type == 1);

    const Bytes none = {0x12, 0x34, 0x56, 0x78};
    CHECK(SplitAnnexB(none.data(), none.size(), StreamCodec::H265).empty());
    CHECK(SplitAnnexB(nullptr, 0, StreamCodec::H265).empty());
    const Bytes onlyStartCodes = {0, 0, 1, 0, 0, 1, 0, 0, 0, 1};
    CHECK(SplitAnnexB(onlyStartCodes.data(), onlyStartCodes.size(), StreamCodec::H264).empty());
}

TEST_CASE("ClassifyNal knows H.265 and H.264 types", "[bitstream]")
{
    const uint8_t cra[] = {21 << 1, 1, 0x80};
    auto info = ClassifyNal(cra, sizeof(cra), StreamCodec::H265);
    CHECK(info.isIrap);
    CHECK(info.isVcl);

    const uint8_t trailNotFirst[] = {1 << 1, 1, 0x40};
    info = ClassifyNal(trailNotFirst, sizeof(trailNotFirst), StreamCodec::H265);
    CHECK(info.isVcl);
    CHECK_FALSE(info.isIrap);
    CHECK_FALSE(info.firstSliceOfPicture);

    const uint8_t avcIdr[] = {0x65, 0x88};
    info = ClassifyNal(avcIdr, sizeof(avcIdr), StreamCodec::H264);
    CHECK(info.type == 5);
    CHECK(info.isIrap);
    CHECK(info.firstSliceOfPicture);

    const uint8_t avcSps[] = {0x67};
    info = ClassifyNal(avcSps, sizeof(avcSps), StreamCodec::H264);
    CHECK(info.isParameterSet);
    CHECK_FALSE(info.isVcl);

    const uint8_t oneByteHevc[] = {0x40};
    info = ClassifyNal(oneByteHevc, sizeof(oneByteHevc), StreamCodec::H265);
    CHECK_FALSE(info.isVcl); // too short to classify safely
    CHECK(ClassifyNal(nullptr, 0, StreamCodec::H264).size == 0);
}

TEST_CASE("Assembler joins the host's per-NAL keyframe into one access unit", "[assembler]")
{
    Collector c;
    c.Push(HevcVps(), 7);
    c.Push(HevcSps(), 7);
    c.Push(HevcPps(), 7);
    CHECK(c.units.empty());
    CHECK(c.assembler.PendingBytes() > 0);
    c.Push(HevcIdr(3000), 7);
    REQUIRE(c.units.size() == 1);
    const AccessUnit& unit = c.units[0];
    CHECK(unit.keyframe);
    CHECK(unit.hasParameterSets);
    CHECK(unit.frameIndex == 7);
    CHECK(unit.data == Concat({HevcVps(), HevcSps(), HevcPps(), HevcIdr(3000)}));
    CHECK(c.assembler.PendingBytes() == 0);

    c.Push(HevcTrail(500), 8);
    REQUIRE(c.units.size() == 2);
    CHECK_FALSE(c.units[1].keyframe);
    CHECK(c.units[1].data == HevcTrail(500));
}

TEST_CASE("Assembler accepts bare NAL payloads without start codes", "[assembler]")
{
    Collector c;
    Bytes bare = HevcTrail(10);
    bare.erase(bare.begin(), bare.begin() + 4);
    c.Push(bare, 1);
    REQUIRE(c.units.size() == 1);
    CHECK(c.units[0].data == HevcTrail(10)); // start code added back
}

TEST_CASE("Assembler handles several NAL units in one push and H.264 streams", "[assembler]")
{
    Collector c;
    c.Push(Concat({AvcSps(), AvcPps(), AvcIdr(900)}), 3, StreamCodec::H264);
    REQUIRE(c.units.size() == 1);
    CHECK(c.units[0].keyframe);
    CHECK(c.units[0].codec == StreamCodec::H264);
    c.Push(AvcNonIdr(100), 4, StreamCodec::H264);
    REQUIRE(c.units.size() == 2);
    CHECK_FALSE(c.units[1].keyframe);
}

TEST_CASE("Assembler drops pending parameter sets when the codec switches", "[assembler]")
{
    Collector c;
    c.Push(HevcVps(), 1);
    c.Push(HevcSps(), 1);
    c.Push(AvcSps(), 2, StreamCodec::H264);
    c.Push(AvcPps(), 2, StreamCodec::H264);
    c.Push(AvcIdr(100), 2, StreamCodec::H264);
    REQUIRE(c.units.size() == 1);
    CHECK(c.units[0].codec == StreamCodec::H264);
    CHECK(c.units[0].data == Concat({AvcSps(), AvcPps(), AvcIdr(100)}));
    CHECK(c.assembler.GetStats().codecSwitches == 1);
    CHECK(c.assembler.GetStats().droppedOrphans == 1);
}

TEST_CASE("Assembler discards a frame's parameter sets when its slice was lost", "[assembler]")
{
    Collector c;
    c.Push(HevcVps(), 10);
    c.Push(HevcSps(), 10);
    c.Push(HevcPps(), 10);
    // frame 10's IDR slice was lost in transit; frame 11 is a P-frame
    c.Push(HevcTrail(50), 11);
    REQUIRE(c.units.size() == 1);
    CHECK(c.units[0].frameIndex == 11);
    CHECK_FALSE(c.units[0].keyframe);
    CHECK_FALSE(c.units[0].hasParameterSets); // stale headers are not carried into frame 11
    CHECK(c.units[0].data == HevcTrail(50));
    CHECK(c.assembler.GetStats().droppedOrphans == 1);
}

TEST_CASE("Assembler marks later slices of an already emitted picture", "[assembler]")
{
    Collector c;
    c.Push(HevcIdr(100, true), 5);
    c.Push(HevcIdr(100, false), 5); // second slice of the same picture
    c.Push(HevcTrail(100, true), 6);
    REQUIRE(c.units.size() == 3);
    CHECK_FALSE(c.units[0].continuationSlice);
    CHECK(c.units[1].continuationSlice);
    CHECK_FALSE(c.units[2].continuationSlice);
    CHECK(c.assembler.GetStats().continuationSlices == 1);
}

TEST_CASE("Assembler bounds memory when slices never arrive", "[assembler]")
{
    std::vector<AccessUnit> units;
    AccessUnitAssembler assembler([&](AccessUnit&& unit) { units.push_back(std::move(unit)); },
                                  4096);
    const Bytes sps = HevcSps(1000);
    for (int i = 0; i < 100; ++i)
    {
        assembler.Push(sps.data(), sps.size(), static_cast<uint32_t>(i), 0, 0, StreamCodec::H265,
                       false);
        CHECK(assembler.PendingBytes() <= 4096);
    }
    CHECK(assembler.GetStats().droppedOrphans > 0);

    const Bytes huge = HevcIdr(8000);
    assembler.Push(huge.data(), huge.size(), 200, 0, 0, StreamCodec::H265, false);
    CHECK(units.empty());
    CHECK(assembler.GetStats().droppedMalformed >= 1);
}

TEST_CASE("Assembler ignores empty and garbage input", "[assembler]")
{
    Collector c;
    c.assembler.Push(nullptr, 0, 1, 0, 0, StreamCodec::H265, false);
    const Bytes startCodeOnly = {0, 0, 0, 1};
    c.Push(startCodeOnly, 1);
    CHECK(c.units.empty());
    CHECK(c.assembler.GetStats().droppedMalformed == 2);
}

TEST_CASE("Assembler Reset discards pending data", "[assembler]")
{
    Collector c;
    c.Push(HevcVps(), 1);
    c.assembler.Reset();
    CHECK(c.assembler.PendingBytes() == 0);
    c.Push(HevcTrail(10), 2);
    REQUIRE(c.units.size() == 1);
    CHECK_FALSE(c.units[0].hasParameterSets);
}

TEST_CASE("An IRAP picture missing a parameter set is not a keyframe", "[assembler]")
{
    Collector c;
    c.Push(HevcVps(), 1);
    c.Push(HevcSps(), 1); // PPS lost in transit
    c.Push(HevcIdr(100), 1);
    REQUIRE(c.units.size() == 1);
    CHECK_FALSE(c.units[0].keyframe);
    CHECK(c.units[0].irapMissingParameterSets);

    c.Push(AvcPps(), 2, StreamCodec::H264); // SPS lost
    c.Push(AvcIdr(100), 2, StreamCodec::H264);
    REQUIRE(c.units.size() == 2);
    CHECK_FALSE(c.units[1].keyframe);

    c.Push(AvcSps(), 3, StreamCodec::H264);
    c.Push(AvcPps(), 3, StreamCodec::H264);
    c.Push(AvcIdr(100), 3, StreamCodec::H264);
    REQUIRE(c.units.size() == 3);
    CHECK(c.units[2].keyframe);
    CHECK(c.units[2].parameterSetMask == 6);
}
