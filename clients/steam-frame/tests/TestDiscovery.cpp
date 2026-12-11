// SPDX-License-Identifier: MPL-2.0

#include <catch2/catch_test_macros.hpp>

#include <algorithm>

#include "FakeHost.h"
#include "core/Discovery.h"

using namespace oxr::frame;
using namespace oxr::frame::test;

namespace
{
constexpr uint32_t Ip(uint32_t a, uint32_t b, uint32_t c, uint32_t d) { return (a << 24) | (b << 16) | (c << 8) | d; }

LocalInterface Iface(uint32_t address, int prefix, bool up = true, bool loopback = false)
{
    LocalInterface i;
    i.name = "test";
    i.address = address;
    i.netmask = prefix == 0 ? 0u : ~0u << (32 - prefix);
    i.up = up;
    i.loopback = loopback;
    return i;
}

bool Contains(const std::vector<uint32_t>& list, uint32_t value)
{
    return std::find(list.begin(), list.end(), value) != list.end();
}
} // namespace

TEST_CASE("A home /24 is broadcast to and swept, except our own address", "[discovery]")
{
    const auto t = BuildDiscoveryTargets({Iface(Ip(192, 168, 1, 37), 24)});
    CHECK(t.broadcasts == std::vector<uint32_t>{Ip(192, 168, 1, 255)});
    CHECK(t.sweep.size() == 253); // .1-.254 minus ourselves
    CHECK_FALSE(Contains(t.sweep, Ip(192, 168, 1, 37)));
    CHECK_FALSE(Contains(t.sweep, Ip(192, 168, 1, 0)));
    CHECK_FALSE(Contains(t.sweep, Ip(192, 168, 1, 255)));
    CHECK(Contains(t.sweep, Ip(192, 168, 1, 1)));
}

TEST_CASE("The Frame's USB network link (/29) is covered", "[discovery]")
{
    // usb0 seen on the Frame: 10.86.200.233/29 -> hosts .233-.238 (.232 network, .239 broadcast)
    const auto t = BuildDiscoveryTargets({Iface(Ip(10, 86, 200, 233), 29)});
    CHECK(t.broadcasts == std::vector<uint32_t>{Ip(10, 86, 200, 239)});
    CHECK(t.sweep == std::vector<uint32_t>{Ip(10, 86, 200, 234), Ip(10, 86, 200, 235), Ip(10, 86, 200, 236),
                                           Ip(10, 86, 200, 237), Ip(10, 86, 200, 238)});
}

TEST_CASE("Large networks get a broadcast but no sweep", "[discovery]")
{
    const auto t = BuildDiscoveryTargets({Iface(Ip(10, 56, 16, 5), 16)});
    CHECK(t.broadcasts == std::vector<uint32_t>{Ip(10, 56, 255, 255)});
    CHECK(t.sweep.empty());
    // a /22 (1024 addresses) is still swept
    const auto t22 = BuildDiscoveryTargets({Iface(Ip(10, 56, 16, 5), 22)});
    CHECK(t22.sweep.size() == 1021);
}

TEST_CASE("Point-to-point and degenerate interfaces", "[discovery]")
{
    const auto p2p = BuildDiscoveryTargets({Iface(Ip(10, 0, 0, 0), 31)});
    CHECK(p2p.broadcasts.empty());
    CHECK(p2p.sweep == std::vector<uint32_t>{Ip(10, 0, 0, 1)}); // the peer
    CHECK(BuildDiscoveryTargets({Iface(Ip(10, 0, 0, 7), 32)}).sweep.empty());
    CHECK(BuildDiscoveryTargets({Iface(Ip(10, 0, 0, 7), 24, false)}).sweep.empty()); // down
    CHECK(BuildDiscoveryTargets({Iface(Ip(127, 0, 0, 1), 8, true, true)}).broadcasts.empty()); // loopback
    CHECK(BuildDiscoveryTargets({Iface(0, 24)}).sweep.empty()); // no address yet
    LocalInterface weird = Iface(Ip(10, 1, 2, 3), 24);
    weird.netmask = 0xFF00FF00; // non-contiguous
    CHECK(BuildDiscoveryTargets({weird}).broadcasts.empty());
    CHECK(BuildDiscoveryTargets({}).sweep.empty());
}

TEST_CASE("Several interfaces are merged, de-duplicated and capped", "[discovery]")
{
    // Wi-Fi and USB link plus a second address on the same /24
    const auto t = BuildDiscoveryTargets({Iface(Ip(10, 56, 158, 25), 26), Iface(Ip(10, 86, 200, 233), 29),
                                          Iface(Ip(10, 56, 158, 30), 26)});
    CHECK(t.broadcasts.size() == 2);
    CHECK_FALSE(Contains(t.sweep, Ip(10, 56, 158, 25)));
    CHECK_FALSE(Contains(t.sweep, Ip(10, 56, 158, 30))); // our second address is not probed either
    CHECK(t.sweep.size() == 62 - 2 + 5);
    CHECK(std::is_sorted(t.sweep.begin(), t.sweep.end()));

    const auto capped = BuildDiscoveryTargets({Iface(Ip(10, 0, 0, 1), 22), Iface(Ip(10, 1, 0, 1), 22)}, 1024, 1500);
    CHECK(capped.sweep.size() == 1500);
}

TEST_CASE("The machine's interfaces can be listed", "[discovery]")
{
    const auto interfaces = ListLocalInterfaces();
    CHECK(std::any_of(interfaces.begin(), interfaces.end(), [](const LocalInterface& i) { return i.loopback; }));
}

TEST_CASE("With no host configured, the session finds the host by scanning the network", "[discovery][session]")
{
    FakeHost host; // listens on 127.0.0.1
    SessionConfig config = host.MakeClientConfig(FreeUdpPort());
    config.hosts.clear();            // nothing configured
    config.listenForBroadcasts = false;
    config.autoDiscover = true;      // scan only
    config.sweepIntervalNs = 50'000'000;
    // A fake 127.0.0.0/30 "network" where we are .2: the sweep probes .1, where the host is.
    config.interfaceLister = [] {
        LocalInterface i;
        i.name = "fake0";
        i.address = Ip(127, 0, 0, 2);
        i.netmask = ~0u << 2;
        i.up = true;
        return std::vector<LocalInterface>{i};
    };
    int connects = 0;
    SessionCallbacks callbacks;
    callbacks.onConnected = [&](const ParsedAnnounce&, const std::string&) { ++connects; };
    Session session(config, callbacks);
    REQUIRE(session.Start(nullptr));
    REQUIRE(PumpUntil(session, host, [&] { return connects == 1; }));
    CHECK(session.GetHost() == "127.0.0.1");
    CHECK(session.GetStats().discoveryProbesSent >= 1);
}

TEST_CASE("A session with discovery off and no host refuses to start", "[discovery][session]")
{
    SessionConfig config;
    config.listenForBroadcasts = false;
    config.autoDiscover = false;
    Session session(config, {});
    std::string error;
    CHECK_FALSE(session.Start(&error));
    CHECK_FALSE(error.empty());
}
