// SPDX-License-Identifier: MPL-2.0
//
// Small, dependency-free pose/view math shared by tracking and rendering.

#pragma once

#include <cstdint>

namespace oxr::frame
{

struct Vec3
{
    float x = 0, y = 0, z = 0;
};

struct Quat
{
    float x = 0, y = 0, z = 0, w = 1;
};

struct Pose
{
    Quat orientation;
    Vec3 position;
};

struct Fov
{
    float angleLeft = 0, angleRight = 0, angleUp = 0, angleDown = 0; // radians, OpenXR signs
};

constexpr float kDefaultIpdMeters = 0.063f;
constexpr float kMinIpdMeters = 0.03f;
constexpr float kMaxIpdMeters = 0.09f;

bool IsFinite(const Vec3& v);
bool IsFinite(const Quat& q);

// Unit quaternion; zero-length or non-finite input becomes identity.
Quat Normalize(const Quat& q);
Vec3 Rotate(const Quat& q, const Vec3& v);
float Distance(const Vec3& a, const Vec3& b);

// IPD from the two eye positions, clamped to a plausible range (default when implausible).
float PlausibleIpd(const Vec3& leftEye, const Vec3& rightEye);

// Eye pose for a head pose the frame was rendered with: +/- ipd/2 along the head's local X.
Pose EyePoseFromHeadPose(const Pose& head, int eye, float ipd);

struct IntRect
{
    int32_t x = 0, y = 0, width = 0, height = 0;
};

// Largest rect of `sourceAspect` (width/height) centered in a target of the given size. A degenerate
// aspect or target yields the full target.
IntRect AspectFitRect(int32_t targetWidth, int32_t targetHeight, double sourceAspect);

struct UvRect
{
    float u0 = 0, v0 = 0, u1 = 1, v1 = 1;
};

// Splits a side-by-side stereo picture: the visible rectangle of an allocation is divided at its
// horizontal midpoint (left eye = left half). Returns normalized texture coordinates into the
// allocation. eye: 0 = left, 1 = right.
UvRect StereoEyeUv(uint32_t allocWidth, uint32_t allocHeight, uint32_t visibleX, uint32_t visibleY,
                   uint32_t visibleWidth, uint32_t visibleHeight, int eye);

// Per-eye aspect of the stream from the server announce: (renderWidth/2)/renderHeight, falling back
// to the encoded size, then to 1.0.
double StreamEyeAspect(uint32_t renderWidth, uint32_t renderHeight, uint32_t encodedWidth,
                       uint32_t encodedHeight);

} // namespace oxr::frame
