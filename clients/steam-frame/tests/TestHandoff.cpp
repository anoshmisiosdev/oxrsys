// SPDX-License-Identifier: MPL-2.0

#include <catch2/catch_test_macros.hpp>

#include <atomic>
#include <map>
#include <random>
#include <thread>

#include "core/Handoff.h"

using namespace oxr::frame;

namespace
{
AccessUnit Unit(uint32_t frame, bool key)
{
    AccessUnit unit;
    unit.frameIndex = frame;
    unit.keyframe = key;
    unit.data = {0, 0, 0, 1, static_cast<uint8_t>(frame)};
    return unit;
}
} // namespace

TEST_CASE("AccessUnitQueue keeps order and times out when empty", "[handoff]")
{
    AccessUnitQueue queue(4);
    CHECK(queue.Push(Unit(1, true)));
    CHECK(queue.Push(Unit(2, false)));
    CHECK(queue.Pop(0)->frameIndex == 1);
    CHECK(queue.Pop(0)->frameIndex == 2);
    const auto start = std::chrono::steady_clock::now();
    CHECK_FALSE(queue.Pop(20).has_value());
    CHECK(std::chrono::steady_clock::now() - start >= std::chrono::milliseconds(15));
}

TEST_CASE("AccessUnitQueue overflow drops the backlog and waits for a keyframe", "[handoff]")
{
    AccessUnitQueue queue(3);
    queue.Push(Unit(1, true));
    queue.Push(Unit(2, false));
    queue.Push(Unit(3, false));
    CHECK_FALSE(queue.Push(Unit(4, false))); // overflow: ask for a keyframe
    CHECK(queue.Size() == 0);
    CHECK(queue.Push(Unit(5, false)));        // still gated, silently dropped
    CHECK(queue.Size() == 0);
    CHECK(queue.Push(Unit(6, true)));
    CHECK(queue.Size() == 1);
    CHECK(queue.Dropped() == 5);

    // an overflowing keyframe replaces the backlog instead of being dropped
    queue.Push(Unit(7, false));
    queue.Push(Unit(8, false));
    CHECK_FALSE(queue.Push(Unit(9, true)));
    REQUIRE(queue.Size() == 1);
    CHECK(queue.Pop(0)->frameIndex == 9);
}

TEST_CASE("AccessUnitQueue Clear gates until a keyframe; Close wakes waiters", "[handoff]")
{
    AccessUnitQueue queue(4);
    queue.Push(Unit(1, true));
    queue.Clear();
    queue.Push(Unit(2, false));
    CHECK(queue.Size() == 0);
    queue.Push(Unit(3, true));
    CHECK(queue.Size() == 1);

    AccessUnitQueue waiting(4);
    std::thread closer([&] {
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
        waiting.Close();
    });
    const auto start = std::chrono::steady_clock::now();
    CHECK_FALSE(waiting.Pop(5000).has_value());
    CHECK(std::chrono::steady_clock::now() - start < std::chrono::seconds(2));
    closer.join();
    waiting.Push(Unit(1, true)); // ignored after Close
    CHECK(waiting.Size() == 0);
}

TEST_CASE("FrameMailbox returns frames only after the GPU is done with them", "[handoff]")
{
    FrameMailbox<int> mailbox;
    mailbox.Publish(1);
    mailbox.Publish(2); // 1 never reached the renderer
    CHECK(mailbox.TakeReleases() == std::vector<int>{1});
    CHECK(mailbox.Skipped() == 1);

    auto current = mailbox.TakeNewest();
    REQUIRE(current);
    CHECK(*current == 2);
    CHECK_FALSE(mailbox.TakeNewest().has_value());

    mailbox.Publish(3);
    auto next = mailbox.TakeNewest();
    mailbox.Retire(*current, 10); // frame 2 sampled by work signaling 10
    mailbox.GpuProgress(9);
    CHECK(mailbox.TakeReleases().empty());
    CHECK(mailbox.InFlight() == 1);
    mailbox.GpuProgress(10);
    CHECK(mailbox.TakeReleases() == std::vector<int>{2});

    mailbox.Publish(4);
    mailbox.ReleasePending();
    CHECK(mailbox.TakeReleases() == std::vector<int>{4});
    (void)next;
}

TEST_CASE("FrameMailbox under concurrency returns every frame exactly once", "[handoff][threads]")
{
    FrameMailbox<int> mailbox;
    constexpr int kFrames = 20000;
    std::atomic<bool> decoderDone{false};
    std::map<int, int> released;
    std::mutex releasedMutex;

    std::thread decoder([&] {
        for (int i = 0; i < kFrames; ++i)
        {
            mailbox.Publish(i);
            for (int frame : mailbox.TakeReleases())
            {
                std::lock_guard<std::mutex> lock(releasedMutex);
                ++released[frame];
            }
        }
        decoderDone = true;
    });

    std::mt19937 rng(3);
    std::optional<int> current;
    uint64_t gpu = 0;
    uint64_t completed = 0;
    while (!decoderDone || current)
    {
        if (auto frame = mailbox.TakeNewest())
        {
            if (current)
            {
                mailbox.Retire(*current, gpu);
            }
            current = frame;
        }
        else if (decoderDone && current)
        {
            mailbox.Retire(*current, gpu);
            current.reset();
        }
        ++gpu; // a frame of GPU work sampling `current`
        if (rng() % 3 == 0)
        {
            completed = gpu - (rng() % 3); // the GPU lags a little
            mailbox.GpuProgress(completed);
        }
    }
    decoder.join();
    mailbox.GpuProgress(UINT64_MAX);
    mailbox.ReleasePending();
    for (int frame : mailbox.TakeReleases())
    {
        ++released[frame];
    }
    CHECK(mailbox.InFlight() == 0);
    REQUIRE(released.size() == static_cast<size_t>(kFrames));
    for (const auto& [frame, count] : released)
    {
        INFO("frame " << frame);
        REQUIRE(count == 1);
    }
}
