// SPDX-License-Identifier: MPL-2.0
//
// End-to-end invariant under random packet loss, through real sockets:
//   1. every access unit handed to the decoder is byte-identical to a frame the host sent, and
//   2. after any gap in the delivered frame sequence, the first delivered frame is a keyframe.
// Breaking either would put corrupted video in the headset.

#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>

#include <map>

#include "FakeHost.h"

using namespace oxr::frame;
using namespace oxr::frame::test;

TEST_CASE("Under random loss the decoder only ever sees exact frames in decodable order",
          "[pipeline][property]")
{
    const int lossPercent = GENERATE(0, 1, 3, 8);
    const uint8_t codec = GENERATE(0, 1);
    FakeHost host;
    const uint16_t videoPort = FreeUdpPort();
    std::vector<AccessUnit> units;
    SessionCallbacks callbacks;
    callbacks.onAccessUnit = [&](AccessUnit&& unit) { units.push_back(std::move(unit)); };
    SessionConfig config = host.MakeClientConfig(videoPort);
    config.videoStallTimeoutNs = 10'000'000'000; // never reconnect during the test
    // Frames are pushed far faster than 90 Hz here; scale the keyframe-request rate limit to match.
    config.keyframeMinIntervalNs = 1'000'000;
    Session session(config, callbacks);
    REQUIRE(session.Start(nullptr));
    REQUIRE(PumpUntil(session, host, [&] { return session.GetState() == Session::State::Streaming; }));

    std::mt19937 rng(static_cast<unsigned>(lossPercent * 31 + codec));
    std::map<uint32_t, Bytes> sent;
    std::map<uint32_t, bool> isKey;
    const uint32_t frames = 240;
    size_t answeredRequests = 0;
    for (uint32_t frame = 0; frame < frames; ++frame)
    {
        // Like the host: a keyframe every 45 frames, and promptly after a keyframe request.
        bool key = frame % 45 == 0;
        {
            std::lock_guard<std::mutex> lock(host.mutex_);
            if (host.keyframeRequests.size() > answeredRequests)
            {
                answeredRequests = host.keyframeRequests.size();
                key = true;
            }
        }
        std::vector<Bytes> nals;
        const size_t sliceSize = 200 + rng() % (key ? 40000 : 9000);
        if (codec == 0)
        {
            nals = key ? std::vector<Bytes>{HevcVps(), HevcSps(), HevcPps(), HevcIdr(sliceSize)}
                       : std::vector<Bytes>{HevcTrail(sliceSize)};
        }
        else
        {
            nals = key ? std::vector<Bytes>{AvcSps(), AvcPps(), AvcIdr(sliceSize)}
                       : std::vector<Bytes>{AvcNonIdr(sliceSize)};
        }
        // make each frame's bytes unique so a mix-up would be detected
        Bytes& slice = nals.back();
        for (size_t i = 8; i < slice.size(); i += 97)
        {
            slice[i] = static_cast<uint8_t>(1 + (frame + i) % 250);
        }
        Bytes all;
        for (const auto& nal : nals)
        {
            all.insert(all.end(), nal.begin(), nal.end());
        }
        sent[frame] = all;
        isKey[frame] = key;
        host.SendFrame(nals, frame, codec, key, static_cast<int64_t>(frame) * 11'111'111, videoPort,
                       [&](const Datagram&) { return static_cast<int>(rng() % 100) >= lossPercent; });
        session.Poll(0);
        if (frame % 8 == 0)
        {
            PumpUntil(session, host, [] { return false; }, 3);
        }
    }
    PumpUntil(session, host, [] { return false; }, 200);

    REQUIRE_FALSE(units.empty());
    CHECK(units.front().keyframe);
    uint32_t previous = units.front().frameIndex;
    for (size_t i = 0; i < units.size(); ++i)
    {
        const AccessUnit& unit = units[i];
        INFO("unit " << i << " frame " << unit.frameIndex << " loss " << lossPercent << "%");
        REQUIRE(sent.count(unit.frameIndex) == 1);
        CHECK(unit.data == sent[unit.frameIndex]);
        CHECK(unit.keyframe == isKey[unit.frameIndex]);
        CHECK(unit.codec == (codec == 0 ? StreamCodec::H265 : StreamCodec::H264));
        if (i > 0)
        {
            CHECK(unit.frameIndex > previous);
            if (unit.frameIndex != previous + 1)
            {
                CHECK(unit.keyframe); // a gap must be followed by a keyframe
            }
        }
        previous = unit.frameIndex;
    }
    if (lossPercent == 0)
    {
        CHECK(units.size() == frames);
    }
    else
    {
        // FEC + requested keyframes keep most of the stream; 8% packet loss is a stress case.
        CHECK(units.size() > (lossPercent <= 3 ? frames * 2 / 3 : frames / 4));
    }
}
