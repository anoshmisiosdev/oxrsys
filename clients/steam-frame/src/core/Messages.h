// SPDX-License-Identifier: MPL-2.0
//
// Building and parsing OXRSys control-plane messages: server announce, client connect, tracking,
// keyframe requests, discovery and disconnect. Pure functions plus two tiny stateful helpers.

#pragma once

#include <oxrsys/protocol/Protocol.h>

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include "ViewMath.h"

namespace oxr::frame
{

// ---- Wire layout guards (must match the host; see tests/TestProtocolLayout.cpp in the runtime).
static_assert(sizeof(protocol::ServerAnnounce) == 152, "ServerAnnounce layout");
static_assert(sizeof(protocol::ClientConnect) == 96, "ClientConnect layout");
static_assert(sizeof(protocol::VideoPacketHeader) == 24, "VideoPacketHeader layout");
static_assert(sizeof(protocol::TrackingPacket) == 1064, "TrackingPacket layout");
static_assert(sizeof(protocol::RequestKeyframe) == 12, "RequestKeyframe layout");
static_assert(sizeof(protocol::AudioPacketHeader) == 32, "AudioPacketHeader layout");
static_assert(protocol::TRACKING_PACKET_MIN_WIRE_SIZE == 1008, "TrackingPacket min wire size");

struct ParsedAnnounce
{
    protocol::ServerAnnounce announce{}; // zero-padded copy (fields past the received size = 0)
    size_t receivedSize = 0;
    std::string serverName;              // sanitized, bounded
    uint32_t encodedWidth = 0;           // effective stream size (encoded, else render)
    uint32_t encodedHeight = 0;
    bool hasV11Fields = false;
    bool hasV12Fields = false;
};

enum class AnnounceError
{
    None,
    TooShort,
    WrongType,
    BadPorts,
    BadDimensions,
};

const char* AnnounceErrorName(AnnounceError error);

AnnounceError ParseServerAnnounce(const uint8_t* data, size_t size, ParsedAnnounce* out);

struct ClientConnectParams
{
    std::string deviceName = "Steam Frame";
    uint32_t refreshRateHz = 90;
    uint32_t maxBitrateMbps = 0; // 0 = use the server's configured bitrate
    bool supportH265 = true;
    bool supportH264 = true;
    bool audioOutput = false;    // advertise AUDIO_OUTPUT + UDP_AUDIO
};

protocol::ClientConnect BuildClientConnect(const ClientConnectParams& params);

// The display refresh to announce to the host, from measured frame periods (ns). Uses the median and
// snaps to a standard headset rate within 4% (72, 80, 90, 120...), so a few slow frames while the
// compositor settles cannot make the host encode at e.g. 62 fps for a 72 Hz display (which repeats
// a frame every few refreshes: periodic judder). Returns 0 without usable samples.
uint32_t RefreshRateFromPeriods(std::vector<int64_t> periodsNs);

// One-byte messages.
std::vector<uint8_t> BuildDiscoveryRequest();
std::vector<uint8_t> BuildDisconnect();

// Limits keyframe requests to one per interval and merges reasons that come in between.
class KeyframeRequestLimiter
{
public:
    explicit KeyframeRequestLimiter(int64_t minIntervalNs = 100'000'000) : minIntervalNs_(minIntervalNs) {}

    // Records a reason. Returns true (and fills `out`) when a request should be sent now.
    bool Request(uint32_t reasonFlags, uint32_t detail, int64_t nowNs, protocol::RequestKeyframe* out);
    // Sends merged pending reasons once the interval has elapsed.
    bool Poll(int64_t nowNs, protocol::RequestKeyframe* out);
    void Reset();

private:
    int64_t minIntervalNs_;
    int64_t lastSentNs_ = 0;
    bool sentOnce_ = false;
    uint32_t pendingReasons_ = 0;
    uint32_t pendingDetail_ = 0;
};

// ---- Tracking

struct ControllerSample
{
    bool active = false;   // grip pose action active and pose valid
    Pose grip;
    bool aimValid = false;
    Pose aim;
    float trigger = 0;
    float squeeze = 0;
    float thumbstick[2] = {0, 0};
    bool primaryButton = false;   // A (right) / X (left)
    bool secondaryButton = false; // B (right) / Y (left)
    bool menuButton = false;      // left hand only on the wire
    bool thumbstickClick = false;
};

struct TrackingSample
{
    int64_t timeNs = 0;     // predicted display time (XrTime)
    bool headValid = false;
    Pose leftEye;
    Pose rightEye;
    Fov leftEyeFov;
    bool velocityValid = false;
    Vec3 headLinearVelocity;
    Vec3 headAngularVelocity;
    ControllerSample controllers[2]; // 0 = left, 1 = right
};

// Builds tracking packets and keeps their timestamps strictly increasing (the host drops packets
// whose timestamp is not newer than the last one it accepted).
class TrackingPacketBuilder
{
public:
    protocol::TrackingPacket Build(const TrackingSample& sample);
    void Reset()
    {
        lastTimestampNs_ = 0;
        haveLastHead_ = false;
    }
    int64_t LastTimestampNs() const { return lastTimestampNs_; }

private:
    int64_t lastTimestampNs_ = 0;
    // Head pose of the last packet with valid tracking; repeated while tracking is lost so the
    // host does not see the head jump to the origin.
    bool haveLastHead_ = false;
    Pose lastHead_;
};

} // namespace oxr::frame
