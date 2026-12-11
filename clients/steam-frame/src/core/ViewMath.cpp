// SPDX-License-Identifier: MPL-2.0

#include "ViewMath.h"

#include <algorithm>
#include <cmath>

namespace oxr::frame
{

bool IsFinite(const Vec3& v) { return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z); }

bool IsFinite(const Quat& q)
{
    return std::isfinite(q.x) && std::isfinite(q.y) && std::isfinite(q.z) && std::isfinite(q.w);
}

Quat Normalize(const Quat& q)
{
    if (!IsFinite(q))
    {
        return Quat{};
    }
    const double x = static_cast<double>(q.x);
    const double y = static_cast<double>(q.y);
    const double z = static_cast<double>(q.z);
    const double w = static_cast<double>(q.w);
    const double lengthSquared = x * x + y * y + z * z + w * w;
    if (!(lengthSquared > 1e-12) || !std::isfinite(lengthSquared))
    {
        return Quat{};
    }
    const double inverse = 1.0 / std::sqrt(lengthSquared);
    return Quat{static_cast<float>(x * inverse), static_cast<float>(y * inverse),
                static_cast<float>(z * inverse), static_cast<float>(w * inverse)};
}

Vec3 Rotate(const Quat& q, const Vec3& v)
{
    // v' = v + 2w(u x v) + 2(u x (u x v)), u = (x, y, z)
    const float tx = 2.0f * (q.y * v.z - q.z * v.y);
    const float ty = 2.0f * (q.z * v.x - q.x * v.z);
    const float tz = 2.0f * (q.x * v.y - q.y * v.x);
    return Vec3{v.x + q.w * tx + (q.y * tz - q.z * ty), v.y + q.w * ty + (q.z * tx - q.x * tz),
                v.z + q.w * tz + (q.x * ty - q.y * tx)};
}

float Distance(const Vec3& a, const Vec3& b)
{
    const float dx = b.x - a.x;
    const float dy = b.y - a.y;
    const float dz = b.z - a.z;
    return std::sqrt(dx * dx + dy * dy + dz * dz);
}

float PlausibleIpd(const Vec3& leftEye, const Vec3& rightEye)
{
    if (!IsFinite(leftEye) || !IsFinite(rightEye))
    {
        return kDefaultIpdMeters;
    }
    const float ipd = Distance(leftEye, rightEye);
    if (!std::isfinite(ipd) || ipd < kMinIpdMeters || ipd > kMaxIpdMeters)
    {
        return kDefaultIpdMeters;
    }
    return ipd;
}

Pose EyePoseFromHeadPose(const Pose& head, int eye, float ipd)
{
    if (!std::isfinite(ipd) || ipd < kMinIpdMeters || ipd > kMaxIpdMeters)
    {
        ipd = kDefaultIpdMeters;
    }
    Pose result;
    result.orientation = Normalize(head.orientation);
    const Vec3 base = IsFinite(head.position) ? head.position : Vec3{};
    const float side = eye == 0 ? -0.5f : 0.5f;
    const Vec3 offset = Rotate(result.orientation, Vec3{side * ipd, 0.0f, 0.0f});
    result.position = Vec3{base.x + offset.x, base.y + offset.y, base.z + offset.z};
    return result;
}

IntRect AspectFitRect(int32_t targetWidth, int32_t targetHeight, double sourceAspect)
{
    IntRect full{0, 0, std::max(0, targetWidth), std::max(0, targetHeight)};
    if (targetWidth <= 0 || targetHeight <= 0 || !std::isfinite(sourceAspect) ||
        sourceAspect <= 0.0)
    {
        return full;
    }
    const double targetAspect = static_cast<double>(targetWidth) / targetHeight;
    IntRect rect = full;
    if (sourceAspect > targetAspect)
    {
        // Wider than the target: full width, letterboxed.
        rect.height = std::max(1, static_cast<int32_t>(std::lround(targetWidth / sourceAspect)));
        rect.height = std::min(rect.height, targetHeight);
        rect.y = (targetHeight - rect.height) / 2;
    }
    else if (sourceAspect < targetAspect)
    {
        rect.width = std::max(1, static_cast<int32_t>(std::lround(targetHeight * sourceAspect)));
        rect.width = std::min(rect.width, targetWidth);
        rect.x = (targetWidth - rect.width) / 2;
    }
    return rect;
}

UvRect StereoEyeUv(uint32_t allocWidth, uint32_t allocHeight, uint32_t visibleX, uint32_t visibleY,
                   uint32_t visibleWidth, uint32_t visibleHeight, int eye)
{
    if (allocWidth == 0 || allocHeight == 0)
    {
        return UvRect{0, 0, eye == 0 ? 0.5f : 1.0f, 1.0f};
    }
    // Clamp the visible rect into the allocation.
    visibleX = std::min(visibleX, allocWidth);
    visibleY = std::min(visibleY, allocHeight);
    if (visibleWidth == 0 || visibleX + static_cast<uint64_t>(visibleWidth) > allocWidth)
    {
        visibleWidth = allocWidth - visibleX;
    }
    if (visibleHeight == 0 || visibleY + static_cast<uint64_t>(visibleHeight) > allocHeight)
    {
        visibleHeight = allocHeight - visibleY;
    }
    const uint32_t half = visibleWidth / 2;
    const uint32_t x0 = eye == 0 ? visibleX : visibleX + half;
    const uint32_t x1 = eye == 0 ? visibleX + half : visibleX + visibleWidth;
    UvRect uv;
    uv.u0 = static_cast<float>(static_cast<double>(x0) / allocWidth);
    uv.u1 = static_cast<float>(static_cast<double>(x1) / allocWidth);
    uv.v0 = static_cast<float>(static_cast<double>(visibleY) / allocHeight);
    uv.v1 = static_cast<float>(static_cast<double>(visibleY + visibleHeight) / allocHeight);
    return uv;
}

double StreamEyeAspect(uint32_t renderWidth, uint32_t renderHeight, uint32_t encodedWidth,
                       uint32_t encodedHeight)
{
    if (renderWidth >= 2 && renderHeight > 0)
    {
        return (renderWidth / 2.0) / renderHeight;
    }
    if (encodedWidth >= 2 && encodedHeight > 0)
    {
        return (encodedWidth / 2.0) / encodedHeight;
    }
    return 1.0;
}

} // namespace oxr::frame
