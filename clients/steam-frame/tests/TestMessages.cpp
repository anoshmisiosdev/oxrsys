// SPDX-License-Identifier: MPL-2.0

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <cstring>
#include <limits>

#include "core/Messages.h"

using namespace oxr::frame;
namespace protocol = oxr::protocol;
using Catch::Approx;

namespace
{
std::vector<uint8_t> AnnounceBytes(size_t size, const char* name = "OXRSys Runtime")
{
    protocol::ServerAnnounce a{};
    a.versionMinor = 2;
    a.renderWidth = 3024;
    a.renderHeight = 1680;
    a.refreshRateHz = 90;
    a.encodedWidth = 2048;
    a.encodedHeight = 1136;
    std::memset(a.serverName, 0, sizeof(a.serverName));
    std::strncpy(a.serverName, name, sizeof(a.serverName));
    a.audioPort = 5555;
    std::vector<uint8_t> bytes(sizeof(a));
    std::memcpy(bytes.data(), &a, sizeof(a));
    bytes.resize(size);
    return bytes;
}

constexpr float kNaN = std::numeric_limits<float>::quiet_NaN();
constexpr float kInf = std::numeric_limits<float>::infinity();
} // namespace

TEST_CASE("Full v1.2 announce parses", "[messages][announce]")
{
    const auto bytes = AnnounceBytes(sizeof(protocol::ServerAnnounce));
    ParsedAnnounce parsed;
    REQUIRE(ParseServerAnnounce(bytes.data(), bytes.size(), &parsed) == AnnounceError::None);
    CHECK(parsed.serverName == "OXRSys Runtime");
    CHECK(parsed.encodedWidth == 2048);
    CHECK(parsed.encodedHeight == 1136);
    CHECK(parsed.hasV11Fields);
    CHECK(parsed.hasV12Fields);
    CHECK(parsed.announce.audioPort == 5555);
}

TEST_CASE("A v1.0 (92-byte) announce keeps protocol defaults for missing fields", "[messages][announce]")
{
    const auto bytes = AnnounceBytes(protocol::SERVER_ANNOUNCE_BASE_SIZE);
    ParsedAnnounce parsed;
    REQUIRE(ParseServerAnnounce(bytes.data(), bytes.size(), &parsed) == AnnounceError::None);
    CHECK_FALSE(parsed.hasV11Fields);
    CHECK(parsed.announce.audioPort == protocol::AUDIO_PORT);
    CHECK(parsed.announce.foveationEdgeRatioX == 1.0f);
    CHECK(parsed.announce.spatialPort == protocol::SPATIAL_PORT);
}

TEST_CASE("Announce validation rejects bad input", "[messages][announce]")
{
    ParsedAnnounce parsed;
    auto bytes = AnnounceBytes(sizeof(protocol::ServerAnnounce));
    CHECK(ParseServerAnnounce(nullptr, 0, &parsed) == AnnounceError::TooShort);
    CHECK(ParseServerAnnounce(bytes.data(), 91, &parsed) == AnnounceError::TooShort);

    auto wrongType = bytes;
    wrongType[0] = 0x02;
    CHECK(ParseServerAnnounce(wrongType.data(), wrongType.size(), &parsed) == AnnounceError::WrongType);

    protocol::ServerAnnounce a;
    std::memcpy(&a, bytes.data(), sizeof(a));
    auto with = [&](auto mutate) {
        protocol::ServerAnnounce copy = a;
        mutate(copy);
        std::vector<uint8_t> out(sizeof(copy));
        std::memcpy(out.data(), &copy, sizeof(copy));
        return ParseServerAnnounce(out.data(), out.size(), &parsed);
    };
    CHECK(with([](auto& x) { x.videoPort = 0; }) == AnnounceError::BadPorts);
    CHECK(with([](auto& x) { x.trackingPort = 0; }) == AnnounceError::BadPorts);
    CHECK(with([](auto& x) { x.renderWidth = 0; }) == AnnounceError::BadDimensions);
    CHECK(with([](auto& x) { x.renderHeight = 100000; }) == AnnounceError::BadDimensions);
    CHECK(with([](auto& x) { x.encodedWidth = 0xFFFFFFFF; }) == AnnounceError::BadDimensions);
    CHECK(with([](auto& x) {
              x.encodedWidth = 0;
              x.encodedHeight = 0;
          }) == AnnounceError::None);
    CHECK(parsed.encodedWidth == 3024); // falls back to the render size
    CHECK(parsed.encodedHeight == 1680);
}

TEST_CASE("Server names are bounded and sanitized", "[messages][announce]")
{
    auto bytes = AnnounceBytes(sizeof(protocol::ServerAnnounce));
    const size_t nameOffset = offsetof(protocol::ServerAnnounce, serverName);
    std::memset(bytes.data() + nameOffset, 'A', 64); // no terminator at all
    bytes[nameOffset + 3] = '\n';
    ParsedAnnounce parsed;
    REQUIRE(ParseServerAnnounce(bytes.data(), bytes.size(), &parsed) == AnnounceError::None);
    CHECK(parsed.serverName.size() == 64);
    CHECK(parsed.serverName[3] == '?');
}

TEST_CASE("Oversized announce datagrams parse their known prefix", "[messages][announce]")
{
    auto bytes = AnnounceBytes(sizeof(protocol::ServerAnnounce));
    bytes.resize(4096, 0xEE);
    ParsedAnnounce parsed;
    CHECK(ParseServerAnnounce(bytes.data(), bytes.size(), &parsed) == AnnounceError::None);
}

TEST_CASE("ClientConnect carries the handshake fields", "[messages][connect]")
{
    ClientConnectParams params;
    params.deviceName = "Steam Frame";
    params.refreshRateHz = 90;
    auto c = BuildClientConnect(params);
    CHECK(c.type == protocol::MessageType::ClientConnect);
    CHECK(c.versionMajor == 1);
    CHECK(c.versionMinor == 2);
    CHECK(c.supportedCodecs ==
          (protocol::CLIENT_CODEC_CAPABILITY_H265 | protocol::CLIENT_CODEC_CAPABILITY_H264));
    CHECK(c.preferredCodec == static_cast<uint32_t>(protocol::VideoCodec::H265));
    CHECK(c.maxBitrateMbps == protocol::CLIENT_MAX_BITRATE_USE_SERVER_CONFIG);
    CHECK(c.clientCapabilities == 0); // no reconfigure/foveation promises we cannot keep
    CHECK(std::string(c.deviceName) == "Steam Frame");
    CHECK(c.audioSampleRateHz == 48000);
}

TEST_CASE("ClientConnect edge cases", "[messages][connect]")
{
    ClientConnectParams params;
    params.supportH265 = false;
    params.supportH264 = false;
    auto c = BuildClientConnect(params);
    CHECK(c.supportedCodecs == protocol::CLIENT_CODEC_CAPABILITY_H265); // never advertise nothing

    params.supportH264 = true;
    c = BuildClientConnect(params);
    CHECK(c.supportedCodecs == protocol::CLIENT_CODEC_CAPABILITY_H264);
    CHECK(c.preferredCodec == static_cast<uint32_t>(protocol::VideoCodec::H264));

    params.deviceName = std::string(200, 'x');
    c = BuildClientConnect(params);
    CHECK(std::strlen(c.deviceName) == 63);

    params.maxBitrateMbps = 5000;
    params.refreshRateHz = 0;
    c = BuildClientConnect(params);
    CHECK(c.maxBitrateMbps == protocol::STREAMING_MAX_BITRATE_MBPS);
    CHECK(c.refreshRateHz == 90);

    params.audioOutput = true;
    c = BuildClientConnect(params);
    CHECK(c.clientCapabilities ==
          (protocol::CLIENT_CAPABILITY_AUDIO_OUTPUT | protocol::CLIENT_CAPABILITY_UDP_AUDIO));
}

TEST_CASE("One-byte control messages", "[messages]")
{
    CHECK(BuildDiscoveryRequest() == std::vector<uint8_t>{0x04});
    CHECK(BuildDisconnect() == std::vector<uint8_t>{0x03});
}

TEST_CASE("Keyframe requests are rate limited and merged", "[messages][keyframe]")
{
    KeyframeRequestLimiter limiter(100);
    protocol::RequestKeyframe out;
    REQUIRE(limiter.Request(protocol::KEYFRAME_REASON_FRAME_LOSS, 3, 1000, &out));
    CHECK(out.type == protocol::ControlType::RequestKeyframe);
    CHECK(out.reasonFlags == protocol::KEYFRAME_REASON_FRAME_LOSS);
    CHECK(out.detail == 3);

    CHECK_FALSE(limiter.Request(protocol::KEYFRAME_REASON_DECODE_STALL, 50, 1050, &out));
    CHECK_FALSE(limiter.Request(protocol::KEYFRAME_REASON_FRAME_LOSS, 9, 1099, &out));
    CHECK_FALSE(limiter.Poll(1099, &out));
    REQUIRE(limiter.Poll(1100, &out));
    CHECK(out.reasonFlags ==
          (protocol::KEYFRAME_REASON_DECODE_STALL | protocol::KEYFRAME_REASON_FRAME_LOSS));
    CHECK(out.detail == 50);
    CHECK_FALSE(limiter.Poll(5000, &out)); // nothing pending

    // a clock that jumps backwards must not block requests forever
    REQUIRE(limiter.Request(protocol::KEYFRAME_REASON_FRAME_LOSS, 0, 10, &out));
}

TEST_CASE("Tracking timestamps strictly increase whatever the input", "[messages][tracking]")
{
    TrackingPacketBuilder builder;
    TrackingSample sample;
    int64_t last = 0;
    for (int64_t t : {1000LL, 1000LL, 999LL, 0LL, -50LL, 5000LL, 4999LL})
    {
        sample.timeNs = t;
        const auto packet = builder.Build(sample);
        CHECK(packet.timestampNs > last);
        last = packet.timestampNs;
    }
    CHECK(last == 5001);
    builder.Reset();
    sample.timeNs = 10;
    CHECK(builder.Build(sample).timestampNs == 10);
}

TEST_CASE("Tracking head pose is the eye midpoint with a normalized orientation", "[messages][tracking]")
{
    TrackingPacketBuilder builder;
    TrackingSample sample;
    sample.timeNs = 1;
    sample.headValid = true;
    sample.leftEye.position = {-0.032f, 1.6f, 0.0f};
    sample.rightEye.position = {0.032f, 1.6f, 0.0f};
    sample.leftEye.orientation = {0, 0, 0, 2}; // not unit length
    sample.rightEye.orientation = {0, 0, 0, 2};
    sample.leftEyeFov = {-0.9f, 0.8f, 0.85f, -0.95f};
    const auto packet = builder.Build(sample);
    CHECK(packet.headPosition[0] == Approx(0.0f).margin(1e-6));
    CHECK(packet.headPosition[1] == Approx(1.6f));
    CHECK(packet.headOrientation[3] == Approx(1.0f));
    CHECK(packet.ipd == Approx(0.064f));
    CHECK(packet.eyeFov[0] == -0.9f);
    CHECK(packet.eyeFov[1] == 0.8f);
    CHECK(packet.eyeFov[2] == 0.85f);
    CHECK(packet.eyeFov[3] == -0.95f);
}

TEST_CASE("Invalid tracking repeats the last good head and sanitizes everything", "[messages][tracking]")
{
    TrackingPacketBuilder builder;
    TrackingSample good;
    good.timeNs = 1;
    good.headValid = true;
    good.leftEye.position = {-0.03f, 1.5f, 0.2f};
    good.rightEye.position = {0.03f, 1.5f, 0.2f};
    builder.Build(good);

    TrackingSample bad = good;
    bad.timeNs = 2;
    bad.leftEye.position.x = kNaN;
    bad.leftEyeFov = {kNaN, 0, 0, 0};
    bad.velocityValid = true;
    bad.headLinearVelocity = {kInf, 0, 0};
    const auto packet = builder.Build(bad);
    CHECK(packet.headPosition[1] == Approx(1.5f));
    CHECK(packet.headPosition[2] == Approx(0.2f));
    CHECK(packet.ipd == kDefaultIpdMeters);
    CHECK(packet.eyeFov[0] < 0.0f);
    CHECK(packet.eyeFov[1] > 0.0f);
    CHECK(packet.headLinearVelocity[0] == 0.0f);
    const float* floats = reinterpret_cast<const float*>(&packet.headPosition);
    const size_t floatCount = (sizeof(packet) - offsetof(protocol::TrackingPacket, headPosition)) / sizeof(float);
    for (size_t i = 0; i < floatCount; ++i)
    {
        INFO("float #" << i);
        CHECK(std::isfinite(floats[i]));
    }

    // never-valid head: identity orientation, origin
    TrackingPacketBuilder fresh;
    TrackingSample none;
    const auto empty = fresh.Build(none);
    CHECK(empty.headOrientation[3] == 1.0f);
    CHECK(empty.headPosition[1] == 0.0f);
}

TEST_CASE("Degenerate or reversed FOV is replaced", "[messages][tracking]")
{
    TrackingPacketBuilder builder;
    TrackingSample sample;
    sample.leftEyeFov = {0.5f, -0.5f, 0.5f, -0.5f}; // left > right
    auto packet = builder.Build(sample);
    CHECK(packet.eyeFov[0] < packet.eyeFov[1]);
    sample.leftEyeFov = {-2.0f, 2.0f, 2.0f, -2.0f}; // > 90 degrees per side
    packet = builder.Build(sample);
    CHECK(std::fabs(packet.eyeFov[0]) < 1.55f);
}

TEST_CASE("Controllers: flags only for active finite poses, aim falls back to grip", "[messages][tracking]")
{
    TrackingPacketBuilder builder;
    TrackingSample sample;
    ControllerSample& left = sample.controllers[0];
    ControllerSample& right = sample.controllers[1];
    left.active = true;
    left.grip.position = {-0.2f, 1.0f, -0.3f};
    right.active = true;
    right.grip.position = {kNaN, 1.0f, -0.3f}; // invalid pose
    right.trigger = 0.5f;
    auto packet = builder.Build(sample);
    CHECK(packet.trackingFlags == protocol::TRACKING_FLAG_LEFT_CONTROLLER_ACTIVE);
    CHECK(packet.leftControllerPos[0] == -0.2f);
    CHECK(packet.leftControllerAimPos[0] == -0.2f); // aim fallback
    CHECK(packet.rightTrigger == 0.5f);             // analog still sent

    left.aimValid = true;
    left.aim.position = {1, 2, 3};
    packet = builder.Build(sample);
    CHECK(packet.leftControllerAimPos[2] == 3.0f);
}

TEST_CASE("Button and analog mapping matches the Android client", "[messages][tracking]")
{
    TrackingPacketBuilder builder;
    TrackingSample sample;
    auto& l = sample.controllers[0];
    auto& r = sample.controllers[1];
    l.primaryButton = true;   // X
    l.secondaryButton = true; // Y
    l.menuButton = true;
    l.thumbstickClick = true;
    r.primaryButton = true;   // A
    r.secondaryButton = true; // B
    r.menuButton = true;      // right menu is not on the wire
    r.thumbstickClick = true;
    l.trigger = 2.0f;
    l.squeeze = kNaN;
    l.thumbstick[0] = -3.0f;
    l.thumbstick[1] = 0.25f;
    const auto packet = builder.Build(sample);
    CHECK(packet.buttonState ==
          (protocol::BUTTON_X | protocol::BUTTON_Y | protocol::BUTTON_MENU |
           protocol::BUTTON_LEFT_THUMBSTICK | protocol::BUTTON_A | protocol::BUTTON_B |
           protocol::BUTTON_RIGHT_THUMBSTICK));
    CHECK(packet.leftTrigger == 1.0f);
    CHECK(packet.leftGrip == 0.0f);
    CHECK(packet.leftThumbstick[0] == -1.0f);
    CHECK(packet.leftThumbstick[1] == 0.25f);
    CHECK((packet.buttonState & (protocol::BUTTON_LEFT_TRIGGER | protocol::BUTTON_RIGHT_GRIP)) == 0);
}

TEST_CASE("Tracking packets are fully initialized (no stack garbage on the wire)", "[messages][tracking]")
{
    TrackingPacketBuilder a;
    TrackingPacketBuilder b;
    TrackingSample sample;
    sample.timeNs = 77;
    const auto p1 = a.Build(sample);
    const auto p2 = b.Build(sample);
    CHECK(std::memcmp(&p1, &p2, sizeof(p1)) == 0);
}

TEST_CASE("Refresh rate is measured robustly and snapped to a headset rate", "[messages][refresh]")
{
    auto periods = [](double hz, size_t n) { return std::vector<int64_t>(n, static_cast<int64_t>(1e9 / hz)); };
    CHECK(RefreshRateFromPeriods(periods(90.0, 90)) == 90);
    CHECK(RefreshRateFromPeriods(periods(71.9, 90)) == 72);
    CHECK(RefreshRateFromPeriods(periods(119.0, 90)) == 120);
    // a few compositor hitches must not drag the result down (mean would say ~62 Hz)
    auto mixed = periods(72.0, 80);
    for (int i = 0; i < 10; ++i)
    {
        mixed.push_back(60'000'000);
    }
    CHECK(RefreshRateFromPeriods(mixed) == 72);
    CHECK(RefreshRateFromPeriods(periods(67.0, 90)) == 67); // non-standard rates pass through
    CHECK(RefreshRateFromPeriods({}) == 0);
    CHECK(RefreshRateFromPeriods({0, -5, 1'000'000'000}) == 0); // implausible periods ignored
}
