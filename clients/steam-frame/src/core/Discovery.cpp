// SPDX-License-Identifier: MPL-2.0

#include "Discovery.h"

#include <arpa/inet.h>
#include <ifaddrs.h>
#include <net/if.h>
#include <netinet/in.h>

#include <set>

namespace oxr::frame
{

std::vector<LocalInterface> ListLocalInterfaces()
{
    std::vector<LocalInterface> out;
    ifaddrs* list = nullptr;
    if (getifaddrs(&list) != 0)
    {
        return out;
    }
    for (ifaddrs* it = list; it; it = it->ifa_next)
    {
        if (!it->ifa_addr || it->ifa_addr->sa_family != AF_INET || !it->ifa_netmask)
        {
            continue;
        }
        LocalInterface entry;
        entry.name = it->ifa_name ? it->ifa_name : "";
        entry.address = ntohl(reinterpret_cast<const sockaddr_in*>(it->ifa_addr)->sin_addr.s_addr);
        entry.netmask = ntohl(reinterpret_cast<const sockaddr_in*>(it->ifa_netmask)->sin_addr.s_addr);
        entry.up = (it->ifa_flags & IFF_UP) && (it->ifa_flags & IFF_RUNNING);
        entry.loopback = (it->ifa_flags & IFF_LOOPBACK) != 0;
        out.push_back(entry);
    }
    freeifaddrs(list);
    return out;
}

namespace
{
bool IsWirelessName(const std::string& name)
{
    for (const char* prefix : {"wl", "wifi", "ath", "ra"})
    {
        if (name.rfind(prefix, 0) == 0)
        {
            return true;
        }
    }
    return false;
}
} // namespace

LinkKind LinkKindFor(uint32_t address, const std::vector<LocalInterface>& interfaces)
{
    for (const LocalInterface& i : interfaces)
    {
        if (!i.up || i.loopback || i.address == 0 || i.netmask == 0)
        {
            continue;
        }
        if ((address & i.netmask) == (i.address & i.netmask))
        {
            return IsWirelessName(i.name) ? LinkKind::Wireless : LinkKind::Wired;
        }
    }
    return LinkKind::Unknown;
}

bool HasWiredLink(const std::vector<LocalInterface>& interfaces)
{
    for (const LocalInterface& i : interfaces)
    {
        if (i.up && !i.loopback && i.address != 0 && !IsWirelessName(i.name))
        {
            return true;
        }
    }
    return false;
}

DiscoveryTargets BuildDiscoveryTargets(const std::vector<LocalInterface>& interfaces,
                                       uint32_t maxSweepAddresses, size_t maxTotalSweep)
{
    DiscoveryTargets targets;
    std::set<uint32_t> broadcasts;
    std::set<uint32_t> sweep;
    std::set<uint32_t> own;
    for (const LocalInterface& i : interfaces)
    {
        own.insert(i.address);
    }
    for (const LocalInterface& i : interfaces)
    {
        if (!i.up || i.loopback || i.address == 0)
        {
            continue;
        }
        const uint32_t mask = i.netmask;
        // Only contiguous masks describe a subnet.
        if (mask != 0 && ((~mask + 1) & ~mask) != 0)
        {
            continue;
        }
        const uint64_t size = static_cast<uint64_t>(~mask) + 1; // addresses in the subnet
        const uint32_t network = i.address & mask;
        const uint32_t broadcast = network | ~mask;
        if (size >= 4)
        {
            broadcasts.insert(broadcast);
        }
        if (size > maxSweepAddresses || size < 2)
        {
            continue; // too big to sweep, or a /32 with nobody else on it
        }
        // /31 (point-to-point): both addresses are hosts; otherwise skip network and broadcast.
        const uint32_t first = size == 2 ? network : network + 1;
        const uint32_t last = size == 2 ? broadcast : broadcast - 1;
        for (uint64_t host = first; host <= last && sweep.size() < maxTotalSweep; ++host)
        {
            if (!own.count(static_cast<uint32_t>(host)))
            {
                sweep.insert(static_cast<uint32_t>(host));
            }
        }
    }
    targets.broadcasts.assign(broadcasts.begin(), broadcasts.end());
    targets.sweep.assign(sweep.begin(), sweep.end());
    return targets;
}

} // namespace oxr::frame
