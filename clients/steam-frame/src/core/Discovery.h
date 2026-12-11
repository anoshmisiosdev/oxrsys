// SPDX-License-Identifier: MPL-2.0
//
// Zero-configuration host discovery. Besides listening for the host's own broadcasts, the client
// asks every network it is attached to: a directed broadcast per interface (a plain
// 255.255.255.255 broadcast only leaves through the default route, so e.g. the Frame's USB network
// link would never be asked), plus - for routers that drop broadcasts but pass unicast - a one-byte
// probe to every address of small subnets. The host answers a probe from any interface.

#pragma once

#include <cstdint>
#include <functional>
#include <string>
#include <vector>

namespace oxr::frame
{

struct LocalInterface
{
    std::string name;
    uint32_t address = 0; // host byte order
    uint32_t netmask = 0; // host byte order
    bool up = false;
    bool loopback = false;
};

using InterfaceLister = std::function<std::vector<LocalInterface>()>;

// The machine's IPv4 interfaces (getifaddrs).
std::vector<LocalInterface> ListLocalInterfaces();

struct DiscoveryTargets
{
    std::vector<uint32_t> broadcasts; // directed broadcast per interface, host byte order
    std::vector<uint32_t> sweep;      // unicast probes, host byte order
};

// Targets for the given interfaces. Down and loopback interfaces are skipped; subnets larger than
// maxSweepAddresses are only broadcast to; the interface's own address is never probed. Results
// are de-duplicated and capped at maxTotalSweep addresses.
DiscoveryTargets BuildDiscoveryTargets(const std::vector<LocalInterface>& interfaces,
                                       uint32_t maxSweepAddresses = 1024,
                                       size_t maxTotalSweep = 4096);

} // namespace oxr::frame
