// SPDX-License-Identifier: MPL-2.0

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <limits>

#include "core/ViewMath.h"

using namespace oxr::frame;
using Catch::Approx;

TEST_CASE("Normalize handles zero, NaN and non-unit quaternions", "[math]")
{
    const float nan = std::numeric_limits<float>::quiet_NaN();
    CHECK(Normalize(Quat{0, 0, 0, 0}).w == 1.0f);
    CHECK(Normalize(Quat{nan, 0, 0, 1}).w == 1.0f);
    CHECK(Normalize(Quat{1e-30f, 0, 0, 0}).w == 1.0f);
    const Quat q = Normalize(Quat{0, 3, 0, 4});
    CHECK(q.y == Approx(0.6f));
    CHECK(q.w == Approx(0.8f));
    const Quat big = Normalize(Quat{3e38f, 3e38f, 0, 0}); // overflow in float, fine in double
    CHECK(std::isfinite(big.x));
    CHECK(big.x == Approx(0.70710678f));
}

TEST_CASE("Rotate by 90 degrees about Y", "[math]")
{
    const float s = std::sqrt(0.5f);
    const Vec3 v = Rotate(Quat{0, s, 0, s}, Vec3{1, 0, 0});
    CHECK(v.x == Approx(0.0f).margin(1e-6));
    CHECK(v.z == Approx(-1.0f));
    const Vec3 same = Rotate(Quat{}, Vec3{1, 2, 3});
    CHECK(same.y == 2.0f);
}

TEST_CASE("IPD is clamped to a plausible range", "[math]")
{
    CHECK(PlausibleIpd({0, 0, 0}, {0.064f, 0, 0}) == Approx(0.064f));
    CHECK(PlausibleIpd({0, 0, 0}, {0, 0, 0}) == kDefaultIpdMeters);
    CHECK(PlausibleIpd({0, 0, 0}, {0.5f, 0, 0}) == kDefaultIpdMeters);
    CHECK(PlausibleIpd({std::numeric_limits<float>::infinity(), 0, 0}, {0, 0, 0}) ==
          kDefaultIpdMeters);
}

TEST_CASE("Eye poses are offset by half the IPD along the head's local X", "[math]")
{
    Pose head;
    head.position = {0, 1.6f, 0};
    const Pose left = EyePoseFromHeadPose(head, 0, 0.064f);
    const Pose right = EyePoseFromHeadPose(head, 1, 0.064f);
    CHECK(left.position.x == Approx(-0.032f));
    CHECK(right.position.x == Approx(0.032f));
    CHECK(left.position.y == Approx(1.6f));

    // head turned 90 degrees left (about +Y): eye offset moves onto Z
    const float s = std::sqrt(0.5f);
    head.orientation = {0, s, 0, s};
    const Pose turned = EyePoseFromHeadPose(head, 1, 0.064f);
    CHECK(turned.position.x == Approx(0.0f).margin(1e-6));
    CHECK(turned.position.z == Approx(-0.032f));

    // garbage head pose and IPD
    Pose broken;
    broken.position = {std::numeric_limits<float>::quiet_NaN(), 0, 0};
    broken.orientation = {0, 0, 0, 0};
    const Pose safe = EyePoseFromHeadPose(broken, 0, -1.0f);
    CHECK(safe.position.x == Approx(-kDefaultIpdMeters / 2));
    CHECK(safe.orientation.w == 1.0f);
}

TEST_CASE("AspectFitRect letterboxes and pillarboxes", "[math]")
{
    IntRect r = AspectFitRect(2000, 2000, 2.0);
    CHECK(r.width == 2000);
    CHECK(r.height == 1000);
    CHECK(r.y == 500);
    r = AspectFitRect(2000, 2000, 0.5);
    CHECK(r.width == 1000);
    CHECK(r.x == 500);
    r = AspectFitRect(1512, 1680, 1512.0 / 1680.0);
    CHECK(r.width == 1512);
    CHECK(r.height == 1680);
    CHECK(r.x == 0);
    CHECK(r.y == 0);
    // degenerate inputs give the full target
    r = AspectFitRect(100, 50, 0.0);
    CHECK(r.width == 100);
    r = AspectFitRect(100, 50, std::numeric_limits<double>::quiet_NaN());
    CHECK(r.height == 50);
    r = AspectFitRect(0, 50, 1.0);
    CHECK(r.width == 0);
    // extreme aspect never yields a zero-sized rect
    r = AspectFitRect(100, 100, 1e9);
    CHECK(r.height >= 1);
}

TEST_CASE("Stereo split uses the visible rect midpoint", "[math]")
{
    UvRect left = StereoEyeUv(2048, 1152, 0, 0, 2048, 1136, 0);
    UvRect right = StereoEyeUv(2048, 1152, 0, 0, 2048, 1136, 1);
    CHECK(left.u0 == 0.0f);
    CHECK(left.u1 == 0.5f);
    CHECK(right.u0 == 0.5f);
    CHECK(right.u1 == 1.0f);
    CHECK(left.v1 == Approx(1136.0f / 1152.0f));

    // odd visible width: left gets floor(w/2), right the rest, no overlap or gap
    left = StereoEyeUv(1001, 10, 0, 0, 1001, 10, 0);
    right = StereoEyeUv(1001, 10, 0, 0, 1001, 10, 1);
    CHECK(left.u1 == right.u0);
    CHECK(right.u1 == 1.0f);

    // offset crop
    left = StereoEyeUv(2000, 1000, 100, 50, 1800, 900, 0);
    CHECK(left.u0 == Approx(0.05f));
    CHECK(left.u1 == Approx(0.5f));
    CHECK(left.v0 == Approx(0.05f));

    // out-of-bounds rect is clamped, zero allocation is safe
    right = StereoEyeUv(1000, 1000, 900, 0, 5000, 0, 1);
    CHECK(right.u1 <= 1.0f);
    right = StereoEyeUv(0, 0, 0, 0, 0, 0, 1);
    CHECK(right.u1 == 1.0f);
}

TEST_CASE("Stream eye aspect falls back sensibly", "[math]")
{
    CHECK(StreamEyeAspect(3024, 1680, 2048, 1136) == Approx(0.9));
    CHECK(StreamEyeAspect(0, 0, 2048, 1024) == Approx(1.0));
    CHECK(StreamEyeAspect(1, 0, 0, 0) == 1.0);
}
