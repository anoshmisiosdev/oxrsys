// SPDX-License-Identifier: MPL-2.0

#include "Messages.h"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace oxr::frame
{
namespace
{
constexpr uint32_t kMaxStreamDimension = 16384;

float Finite(float value, float fallback = 0.0f) { return std::isfinite(value) ? value : fallback; }

float Clamp(float value, float lo, float hi)
{
    if (!std::isfinite(value))
    {
        return 0.0f;
    }
    return std::min(hi, std::max(lo, value));
}

void StorePose(const Pose& pose, float* position, float* orientation)
{
    const Quat q = Normalize(pose.orientation);
    position[0] = Finite(pose.position.x);
    position[1] = Finite(pose.position.y);
    position[2] = Finite(pose.position.z);
    orientation[0] = q.x;
    orientation[1] = q.y;
    orientation[2] = q.z;
    orientation[3] = q.w;
}

bool PoseUsable(const Pose& pose) { return IsFinite(pose.position) && IsFinite(pose.orientation); }

Fov SanitizedFov(const Fov& fov)
{
    const bool finite = std::isfinite(fov.angleLeft) && std::isfinite(fov.angleRight) &&
                        std::isfinite(fov.angleUp) && std::isfinite(fov.angleDown);
    const bool ordered = finite && fov.angleLeft < fov.angleRight && fov.angleDown < fov.angleUp;
    const bool sane = ordered && std::fabs(fov.angleLeft) < 1.55f &&
                      std::fabs(fov.angleRight) < 1.55f && std::fabs(fov.angleUp) < 1.55f &&
                      std::fabs(fov.angleDown) < 1.55f;
    if (sane)
    {
        return fov;
    }
    return Fov{-0.87f, 0.87f, 0.87f, -0.87f}; // ~100 degrees, symmetric
}
} // namespace

const char* AnnounceErrorName(AnnounceError error)
{
    switch (error)
    {
    case AnnounceError::None:
        return "ok";
    case AnnounceError::TooShort:
        return "too short";
    case AnnounceError::WrongType:
        return "not a server announce";
    case AnnounceError::BadPorts:
        return "invalid ports";
    case AnnounceError::BadDimensions:
        return "invalid stream size";
    }
    return "unknown";
}

AnnounceError ParseServerAnnounce(const uint8_t* data, size_t size, ParsedAnnounce* out)
{
    if (!data || size < protocol::SERVER_ANNOUNCE_BASE_SIZE)
    {
        return AnnounceError::TooShort;
    }
    if (data[0] != static_cast<uint8_t>(protocol::MessageType::ServerAnnounce))
    {
        return AnnounceError::WrongType;
    }
    ParsedAnnounce parsed;
    // Defaults for the fields an older host does not send, then the received prefix on top.
    parsed.announce = protocol::ServerAnnounce{};
    const size_t copy = std::min(size, sizeof(protocol::ServerAnnounce));
    std::memcpy(&parsed.announce, data, copy);
    parsed.receivedSize = size;
    parsed.hasV11Fields = size >= offsetof(protocol::ServerAnnounce, spatialPort);
    parsed.hasV12Fields = size >= sizeof(protocol::ServerAnnounce);

    const protocol::ServerAnnounce& a = parsed.announce;
    if (a.videoPort == 0 || a.trackingPort == 0)
    {
        return AnnounceError::BadPorts;
    }
    if (a.renderWidth == 0 || a.renderHeight == 0 || a.renderWidth > kMaxStreamDimension ||
        a.renderHeight > kMaxStreamDimension || a.encodedWidth > kMaxStreamDimension ||
        a.encodedHeight > kMaxStreamDimension)
    {
        return AnnounceError::BadDimensions;
    }
    if (a.encodedWidth > 0 && a.encodedHeight > 0)
    {
        parsed.encodedWidth = a.encodedWidth;
        parsed.encodedHeight = a.encodedHeight;
    }
    else
    {
        parsed.encodedWidth = a.renderWidth;
        parsed.encodedHeight = a.renderHeight;
    }

    size_t nameLength = 0;
    while (nameLength < sizeof(a.serverName) && a.serverName[nameLength] != 0)
    {
        ++nameLength;
    }
    parsed.serverName.assign(a.serverName, nameLength);
    for (char& c : parsed.serverName)
    {
        const unsigned char u = static_cast<unsigned char>(c);
        if (u < 0x20 || u == 0x7f)
        {
            c = '?';
        }
    }
    if (out)
    {
        *out = parsed;
    }
    return AnnounceError::None;
}

protocol::ClientConnect BuildClientConnect(const ClientConnectParams& params)
{
    protocol::ClientConnect connect{};
    connect.type = protocol::MessageType::ClientConnect;
    connect.versionMajor = 1;
    connect.versionMinor = 2;
    const bool h265 = params.supportH265 || !params.supportH264; // never advertise nothing
    connect.supportedCodecs = (h265 ? protocol::CLIENT_CODEC_CAPABILITY_H265 : 0u) |
                              (params.supportH264 ? protocol::CLIENT_CODEC_CAPABILITY_H264 : 0u);
    connect.preferredCodec = static_cast<uint32_t>(h265 ? protocol::VideoCodec::H265
                                                         : protocol::VideoCodec::H264);
    connect.maxBitrateMbps =
        params.maxBitrateMbps == 0
            ? protocol::CLIENT_MAX_BITRATE_USE_SERVER_CONFIG
            : std::min(std::max(params.maxBitrateMbps, protocol::STREAMING_MIN_BITRATE_MBPS),
                       protocol::STREAMING_MAX_BITRATE_MBPS);
    connect.refreshRateHz = (params.refreshRateHz == 0 || params.refreshRateHz > 1000)
                                ? 90u
                                : params.refreshRateHz;
    std::memset(connect.deviceName, 0, sizeof(connect.deviceName));
    const size_t nameLength = std::min(params.deviceName.size(), sizeof(connect.deviceName) - 1);
    std::memcpy(connect.deviceName, params.deviceName.data(), nameLength);
    connect.clientCapabilities =
        params.audioOutput
            ? (protocol::CLIENT_CAPABILITY_AUDIO_OUTPUT | protocol::CLIENT_CAPABILITY_UDP_AUDIO)
            : 0u;
    connect.audioSampleRateHz = 48000;
    return connect;
}

uint32_t RefreshRateFromPeriods(std::vector<int64_t> periodsNs)
{
    periodsNs.erase(std::remove_if(periodsNs.begin(), periodsNs.end(),
                                   [](int64_t p) { return p < 2'000'000 || p > 100'000'000; }), // 10-500 Hz
                    periodsNs.end());
    if (periodsNs.empty())
    {
        return 0;
    }
    std::nth_element(periodsNs.begin(), periodsNs.begin() + static_cast<long>(periodsNs.size() / 2), periodsNs.end());
    const double hz = 1e9 / static_cast<double>(periodsNs[periodsNs.size() / 2]);
    static const double kStandard[] = {60, 72, 75, 80, 90, 96, 100, 120, 144};
    for (double rate : kStandard)
    {
        if (std::fabs(hz - rate) <= rate * 0.04)
        {
            return static_cast<uint32_t>(rate);
        }
    }
    return static_cast<uint32_t>(std::lround(hz));
}

std::vector<uint8_t> BuildDiscoveryRequest()
{
    return {static_cast<uint8_t>(protocol::MessageType::DiscoveryRequest)};
}

std::vector<uint8_t> BuildDisconnect()
{
    return {static_cast<uint8_t>(protocol::MessageType::ServerDisconnect)};
}

bool KeyframeRequestLimiter::Request(uint32_t reasonFlags, uint32_t detail, int64_t nowNs,
                                     protocol::RequestKeyframe* out)
{
    pendingReasons_ |= reasonFlags;
    pendingDetail_ = std::max(pendingDetail_, detail);
    return Poll(nowNs, out);
}

bool KeyframeRequestLimiter::Poll(int64_t nowNs, protocol::RequestKeyframe* out)
{
    if (pendingReasons_ == 0)
    {
        return false;
    }
    if (sentOnce_ && nowNs - lastSentNs_ < minIntervalNs_ && nowNs >= lastSentNs_)
    {
        return false;
    }
    if (out)
    {
        *out = protocol::RequestKeyframe{};
        out->type = protocol::ControlType::RequestKeyframe;
        out->reasonFlags = pendingReasons_;
        out->detail = pendingDetail_;
    }
    pendingReasons_ = 0;
    pendingDetail_ = 0;
    lastSentNs_ = nowNs;
    sentOnce_ = true;
    return true;
}

void KeyframeRequestLimiter::Reset()
{
    lastSentNs_ = 0;
    sentOnce_ = false;
    pendingReasons_ = 0;
    pendingDetail_ = 0;
}

protocol::TrackingPacket TrackingPacketBuilder::Build(const TrackingSample& sample)
{
    protocol::TrackingPacket packet{};
    std::memset(&packet, 0, sizeof(packet));

    int64_t timestamp = sample.timeNs;
    if (timestamp <= lastTimestampNs_)
    {
        timestamp = lastTimestampNs_ + 1;
    }
    lastTimestampNs_ = timestamp;
    packet.timestampNs = timestamp;

    packet.headOrientation[3] = 1.0f;
    packet.leftControllerRot[3] = 1.0f;
    packet.rightControllerRot[3] = 1.0f;
    packet.leftControllerAimRot[3] = 1.0f;
    packet.rightControllerAimRot[3] = 1.0f;

    if (sample.headValid && PoseUsable(sample.leftEye) && PoseUsable(sample.rightEye))
    {
        Pose head;
        head.position = Vec3{(sample.leftEye.position.x + sample.rightEye.position.x) * 0.5f,
                             (sample.leftEye.position.y + sample.rightEye.position.y) * 0.5f,
                             (sample.leftEye.position.z + sample.rightEye.position.z) * 0.5f};
        head.orientation = sample.leftEye.orientation;
        StorePose(head, packet.headPosition, packet.headOrientation);
        lastHead_ = head;
        haveLastHead_ = true;
        packet.ipd = PlausibleIpd(sample.leftEye.position, sample.rightEye.position);
    }
    else
    {
        if (haveLastHead_)
        {
            StorePose(lastHead_, packet.headPosition, packet.headOrientation);
        }
        packet.ipd = kDefaultIpdMeters;
    }

    const Fov fov = SanitizedFov(sample.leftEyeFov);
    packet.eyeFov[0] = fov.angleLeft;
    packet.eyeFov[1] = fov.angleRight;
    packet.eyeFov[2] = fov.angleUp;
    packet.eyeFov[3] = fov.angleDown;

    if (sample.velocityValid && IsFinite(sample.headLinearVelocity) &&
        IsFinite(sample.headAngularVelocity))
    {
        packet.headLinearVelocity[0] = sample.headLinearVelocity.x;
        packet.headLinearVelocity[1] = sample.headLinearVelocity.y;
        packet.headLinearVelocity[2] = sample.headLinearVelocity.z;
        packet.headAngularVelocity[0] = sample.headAngularVelocity.x;
        packet.headAngularVelocity[1] = sample.headAngularVelocity.y;
        packet.headAngularVelocity[2] = sample.headAngularVelocity.z;
    }

    uint32_t buttons = 0;
    for (int hand = 0; hand < 2; ++hand)
    {
        const ControllerSample& c = sample.controllers[hand];
        const bool left = hand == 0;
        if (c.active && PoseUsable(c.grip))
        {
            float* position = left ? packet.leftControllerPos : packet.rightControllerPos;
            float* rotation = left ? packet.leftControllerRot : packet.rightControllerRot;
            float* aimPosition = left ? packet.leftControllerAimPos : packet.rightControllerAimPos;
            float* aimRotation = left ? packet.leftControllerAimRot : packet.rightControllerAimRot;
            StorePose(c.grip, position, rotation);
            StorePose(c.aimValid && PoseUsable(c.aim) ? c.aim : c.grip, aimPosition, aimRotation);
            packet.trackingFlags |= left ? protocol::TRACKING_FLAG_LEFT_CONTROLLER_ACTIVE
                                         : protocol::TRACKING_FLAG_RIGHT_CONTROLLER_ACTIVE;
        }
        // Analog values and buttons are sent even when the pose is lost (as on Android).
        (left ? packet.leftTrigger : packet.rightTrigger) = Clamp(c.trigger, 0.0f, 1.0f);
        (left ? packet.leftGrip : packet.rightGrip) = Clamp(c.squeeze, 0.0f, 1.0f);
        float* stick = left ? packet.leftThumbstick : packet.rightThumbstick;
        stick[0] = Clamp(c.thumbstick[0], -1.0f, 1.0f);
        stick[1] = Clamp(c.thumbstick[1], -1.0f, 1.0f);
        if (c.primaryButton)
        {
            buttons |= left ? protocol::BUTTON_X : protocol::BUTTON_A;
        }
        if (c.secondaryButton)
        {
            buttons |= left ? protocol::BUTTON_Y : protocol::BUTTON_B;
        }
        if (c.menuButton && left)
        {
            buttons |= protocol::BUTTON_MENU;
        }
        if (c.thumbstickClick)
        {
            buttons |= left ? protocol::BUTTON_LEFT_THUMBSTICK : protocol::BUTTON_RIGHT_THUMBSTICK;
        }
    }
    packet.buttonState = buttons;
    return packet;
}

} // namespace oxr::frame
