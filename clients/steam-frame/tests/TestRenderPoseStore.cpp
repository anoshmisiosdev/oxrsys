// SPDX-License-Identifier: MPL-2.0

#include <catch2/catch_test_macros.hpp>

#include "core/RenderPoseStore.h"

using namespace oxr::frame;

namespace
{
ReceivedRenderPose PoseAtUs(int64_t us, float marker = 0)
{
    ReceivedRenderPose pose;
    pose.presentationTimeNs = us * 1000 + 123; // sub-µs part must not break matching
    pose.position[0] = marker;
    return pose;
}
} // namespace

TEST_CASE("Exact match consumes the pose and everything older", "[poses]")
{
    RenderPoseStore store;
    for (int i = 1; i <= 5; ++i)
    {
        store.Store(PoseAtUs(i * 1000, static_cast<float>(i)));
    }
    ReceivedRenderPose out;
    REQUIRE(store.Take(3000, &out));
    CHECK(out.position[0] == 3.0f);
    CHECK(store.Size() == 2);
    CHECK_FALSE(store.Take(2000, &out)); // already consumed
}

TEST_CASE("A miss drops only poses older than the frame", "[poses]")
{
    RenderPoseStore store;
    store.Store(PoseAtUs(1000));
    store.Store(PoseAtUs(5000));
    store.Store(PoseAtUs(2000)); // out of order arrival
    CHECK_FALSE(store.Take(3000, nullptr));
    CHECK(store.Size() == 1);
    CHECK(store.Take(5000, nullptr));
}

TEST_CASE("Storing the same presentation time twice replaces the pose", "[poses]")
{
    RenderPoseStore store;
    store.Store(PoseAtUs(1000, 1));
    store.Store(PoseAtUs(1000, 2));
    CHECK(store.Size() == 1);
    ReceivedRenderPose out;
    REQUIRE(store.Take(1000, &out));
    CHECK(out.position[0] == 2.0f);
}

TEST_CASE("The store is bounded", "[poses]")
{
    RenderPoseStore store;
    for (int i = 0; i < 1000; ++i)
    {
        store.Store(PoseAtUs(i + 1));
    }
    CHECK(store.Size() == RenderPoseStore::kMaxPoses);
    CHECK_FALSE(store.Take(1, nullptr)); // evicted
    CHECK(store.Take(1000, nullptr));
}

TEST_CASE("Fallback uses the latest pose only when it is plausible", "[poses]")
{
    const int64_t period = 11'111'111; // 90 Hz
    SECTION("recent latest pose is used")
    {
        RenderPoseStore store;
        store.Store(PoseAtUs(100000, 7));
        auto result = store.Resolve(110000, period, 0, true);
        CHECK(result.found);
        CHECK(result.usedFallback);
        CHECK(result.pose.position[0] == 7.0f);
    }
    SECTION("disabled fallback")
    {
        RenderPoseStore store;
        store.Store(PoseAtUs(100000));
        CHECK_FALSE(store.Resolve(110000, period, 0, false).found);
    }
    SECTION("pose newer than the frame is rejected")
    {
        RenderPoseStore store;
        store.Store(PoseAtUs(200000));
        CHECK_FALSE(store.Resolve(150000, period, 0, true).found);
    }
    SECTION("pose older than the one already shown is rejected")
    {
        RenderPoseStore store;
        store.Store(PoseAtUs(100000));
        CHECK_FALSE(store.Resolve(110000, period, 105000, true).found);
    }
    SECTION("pose older than max(2 periods, 50 ms) is rejected")
    {
        RenderPoseStore store;
        store.Store(PoseAtUs(100000));
        CHECK(store.Resolve(150000, period, 0, true).found);
        RenderPoseStore store2;
        store2.Store(PoseAtUs(100000));
        CHECK_FALSE(store2.Resolve(150001, period, 0, true).found);
        // a slow 20 Hz display widens the window to 100 ms
        RenderPoseStore store3;
        store3.Store(PoseAtUs(100000));
        CHECK(store3.Resolve(190000, 50'000'000, 0, true).found);
    }
    SECTION("negative or zero display period still allows 50 ms")
    {
        RenderPoseStore store;
        store.Store(PoseAtUs(100000));
        CHECK(store.Resolve(140000, -5, 0, true).found);
    }
    SECTION("empty store")
    {
        RenderPoseStore store;
        CHECK_FALSE(store.Resolve(1000, period, 0, true).found);
    }
    SECTION("Clear forgets the latest pose")
    {
        RenderPoseStore store;
        store.Store(PoseAtUs(100000));
        store.Clear();
        CHECK_FALSE(store.Resolve(100500, period, 0, true).found);
    }
}
