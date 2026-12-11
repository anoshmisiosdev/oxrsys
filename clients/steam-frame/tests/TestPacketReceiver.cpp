// SPDX-License-Identifier: MPL-2.0

#include <catch2/catch_test_macros.hpp>

#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <chrono>
#include <cstring>
#include <thread>

#include "FakeHost.h"
#include "core/PacketReceiver.h"

using namespace oxr::frame;
using namespace oxr::frame::test;

namespace
{
struct Pair
{
    int receiver = -1;
    int sender = -1;
    sockaddr_in to{};

    explicit Pair(int receiveBuffer)
    {
        receiver = OpenLoopbackUdp(0);
        sender = OpenLoopbackUdp(0);
        if (receiveBuffer > 0)
        {
            ::setsockopt(receiver, SOL_SOCKET, SO_RCVBUF, &receiveBuffer, sizeof(receiveBuffer));
        }
        socklen_t length = sizeof(to);
        ::getsockname(receiver, reinterpret_cast<sockaddr*>(&to), &length);
    }
    ~Pair()
    {
        ::close(receiver);
        ::close(sender);
    }
    void Send(uint32_t index, size_t size)
    {
        std::vector<uint8_t> packet(size, static_cast<uint8_t>(index));
        std::memcpy(packet.data(), &index, sizeof(index));
        while (::sendto(sender, packet.data(), packet.size(), 0, reinterpret_cast<sockaddr*>(&to), sizeof(to)) < 0)
        {
            std::this_thread::yield(); // loopback send buffer full: retry
        }
    }
};

uint32_t IndexAt(const PacketReceiver::Batch& batch, size_t offset)
{
    uint32_t index = 0;
    std::memcpy(&index, batch.data.data() + offset, sizeof(index));
    return index;
}

// Collects packets until `count` arrived or the timeout.
PacketReceiver::Batch Collect(PacketReceiver& receiver, size_t count, int timeoutMs)
{
    PacketReceiver::Batch batch;
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeoutMs);
    while (batch.sizes.size() < count && std::chrono::steady_clock::now() < deadline)
    {
        pollfd wake{receiver.WakeFd(), POLLIN, 0};
        if (::poll(&wake, 1, 20) > 0)
        {
            receiver.Take(batch, 100000);
        }
    }
    return batch;
}
} // namespace

TEST_CASE("A keyframe burst survives a tiny kernel buffer while the consumer is busy", "[receiver]")
{
    // 2000 packets of 1424 bytes = 2.8 MB, far beyond a 64 KiB kernel buffer.
    Pair pair(64 * 1024);
    PacketReceiver receiver(pair.receiver);
    REQUIRE(receiver.Start());
    constexpr uint32_t kCount = 2000;
    std::thread sender([&] {
        for (uint32_t i = 0; i < kCount; ++i)
        {
            pair.Send(i, 1424);
            if (i % 200 == 199)
            {
                std::this_thread::sleep_for(std::chrono::milliseconds(1)); // bursts, like a real stream
            }
        }
    });
    std::this_thread::sleep_for(std::chrono::milliseconds(100)); // the session thread is "busy"
    sender.join();
    const PacketReceiver::Batch batch = Collect(receiver, kCount, 3000);
    const PacketReceiver::Stats stats = receiver.GetStats();
    INFO("received " << batch.sizes.size() << " kernel drops " << stats.kernelDrops << " queue drops "
                     << stats.queueDrops << " high water " << stats.maxQueued);
    CHECK(stats.queueDrops == 0);
    // Loopback can still lose a few packets if the scheduler starves the receive thread on a busy
    // CI machine; the queue must hold everything that was read, in order.
    CHECK(batch.sizes.size() >= kCount * 95 / 100);
    size_t offset = 0;
    uint32_t previous = 0;
    for (size_t i = 0; i < batch.sizes.size(); ++i)
    {
        CHECK(batch.sizes[i] == 1424);
        const uint32_t index = IndexAt(batch, offset);
        if (i > 0)
        {
            CHECK(index > previous);
        }
        previous = index;
        offset += batch.sizes[i];
    }
    CHECK(stats.maxQueued > 0);
}

TEST_CASE("A full queue drops the oldest packets and keeps the newest", "[receiver]")
{
    Pair pair(1 << 20);
    PacketReceiver receiver(pair.receiver, 16);
    REQUIRE(receiver.Start());
    for (uint32_t i = 0; i < 40; ++i)
    {
        pair.Send(i, 100);
    }
    // wait until all 40 were read, without taking any
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (receiver.GetStats().received < 40 && std::chrono::steady_clock::now() < deadline)
    {
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    REQUIRE(receiver.GetStats().received == 40);
    PacketReceiver::Batch batch;
    CHECK(receiver.Take(batch, 1000) == 16);
    CHECK(receiver.GetStats().queueDrops == 24);
    CHECK(IndexAt(batch, 0) == 24);
    CHECK(IndexAt(batch, 15 * 100) == 39);
    // the queue is empty again: the wake pipe must not stay readable
    pollfd wake{receiver.WakeFd(), POLLIN, 0};
    CHECK(::poll(&wake, 1, 0) == 0);
}

TEST_CASE("Take in small pieces keeps the wake signal until the queue is empty", "[receiver]")
{
    Pair pair(1 << 20);
    PacketReceiver receiver(pair.receiver);
    REQUIRE(receiver.Start());
    for (uint32_t i = 0; i < 10; ++i)
    {
        pair.Send(i, 64);
    }
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (receiver.GetStats().received < 10 && std::chrono::steady_clock::now() < deadline)
    {
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    PacketReceiver::Batch batch;
    pollfd wake{receiver.WakeFd(), POLLIN, 0};
    CHECK(receiver.Take(batch, 4) == 4);
    CHECK(::poll(&wake, 1, 0) == 1); // more left: still signaled
    CHECK(receiver.Take(batch, 100) == 6);
    CHECK(::poll(&wake, 1, 0) == 0);
    // new packets signal again
    pair.Send(99, 64);
    CHECK(::poll(&wake, 1, 1000) == 1);
}

TEST_CASE("Oversized datagrams are dropped and counted", "[receiver]")
{
    Pair pair(1 << 20);
    PacketReceiver receiver(pair.receiver);
    REQUIRE(receiver.Start());
    pair.Send(1, PacketReceiver::kSlotSize + 500);
    pair.Send(2, 200);
    const PacketReceiver::Batch batch = Collect(receiver, 1, 2000);
    REQUIRE(batch.sizes.size() >= 1);
    // The big one is either rejected (Linux reports its real size) or truncated (other systems).
    const PacketReceiver::Stats stats = receiver.GetStats();
    CHECK((stats.oversized == 1 || batch.sizes.size() == 2));
    CHECK(IndexAt(batch, batch.data.size() - 200) == 2);
}

TEST_CASE("Stopping is prompt with and without traffic, and repeatable", "[receiver]")
{
    Pair pair(1 << 20);
    for (int round = 0; round < 3; ++round)
    {
        PacketReceiver receiver(pair.receiver);
        REQUIRE(receiver.Start());
        if (round == 1)
        {
            pair.Send(7, 300);
        }
        const auto start = std::chrono::steady_clock::now();
        receiver.Stop();
        receiver.Stop(); // second stop is a no-op
        CHECK(std::chrono::steady_clock::now() - start < std::chrono::milliseconds(150));
    }
    PacketReceiver never(pair.receiver); // destroyed without Start
}
