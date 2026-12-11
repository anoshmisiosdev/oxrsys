// SPDX-License-Identifier: MPL-2.0
//
// A loopback stand-in for the OXRSys host's network side: answers discovery requests with an
// announce, records ClientConnect / tracking / keyframe requests / disconnects, and streams
// packetized video exactly as StreamingServer does.

#pragma once

#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <cstring>
#include <functional>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "TestHelpers.h"
#include "core/Session.h"

namespace oxr::frame::test
{

inline int OpenLoopbackUdp(uint16_t port, const char* address = "127.0.0.1")
{
    const int fd = ::socket(AF_INET, SOCK_DGRAM, 0);
    if (fd < 0)
    {
        throw std::runtime_error("socket");
    }
    ::fcntl(fd, F_SETFL, ::fcntl(fd, F_GETFL, 0) | O_NONBLOCK);
    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(port);
    inet_pton(AF_INET, address, &addr.sin_addr);
    if (::bind(fd, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) != 0)
    {
        ::close(fd);
        return -1;
    }
    return fd;
}

inline uint16_t BoundPort(int fd)
{
    sockaddr_in addr{};
    socklen_t length = sizeof(addr);
    ::getsockname(fd, reinterpret_cast<sockaddr*>(&addr), &length);
    return ntohs(addr.sin_port);
}

// A currently free UDP port (small race window, fine for tests).
inline uint16_t FreeUdpPort()
{
    const int fd = OpenLoopbackUdp(0);
    const uint16_t port = BoundPort(fd);
    ::close(fd);
    return port;
}

inline int64_t NowNs()
{
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
               std::chrono::steady_clock::now().time_since_epoch())
        .count();
}

class FakeHost
{
public:
    explicit FakeHost(const char* address = "127.0.0.1", uint16_t controlPort = 0) : address_(address)
    {
        control_ = OpenLoopbackUdp(controlPort, address);
        tracking_ = OpenLoopbackUdp(0, address);
        video_ = OpenLoopbackUdp(0, address);
        if (control_ < 0 || tracking_ < 0 || video_ < 0)
        {
            throw std::runtime_error("FakeHost: cannot bind loopback sockets");
        }
        announce_.renderWidth = 3024;
        announce_.renderHeight = 1680;
        announce_.refreshRateHz = 90;
        announce_.encodedWidth = 2048;
        announce_.encodedHeight = 1136;
        std::memset(announce_.serverName, 0, sizeof(announce_.serverName));
        std::strcpy(announce_.serverName, "Fake OXRSys");
        announce_.trackingPort = BoundPort(tracking_);
        announce_.videoPort = protocol::VIDEO_PORT; // informational; the client binds its own
    }

    ~FakeHost()
    {
        ::close(control_);
        ::close(tracking_);
        ::close(video_);
    }

    uint16_t ControlPort() const { return BoundPort(control_); }
    protocol::ServerAnnounce& Announce() { return announce_; }

    // Client-facing configuration for a Session talking to this host.
    SessionConfig MakeClientConfig(uint16_t clientVideoPort, uint16_t clientAudioPort = 0) const
    {
        SessionConfig config;
        config.hosts = {address_};
        config.listenForBroadcasts = false;
        config.autoDiscover = false; // tests probe the fake host explicitly
        config.controlPort = ControlPort();
        config.videoPort = clientVideoPort;
        config.audioPort = clientAudioPort ? clientAudioPort : FreeUdpPort();
        config.bindAddress = "127.0.0.1";
        config.discoveryIntervalNs = 50'000'000;
        return config;
    }

    // Reads everything pending on the control and tracking sockets.
    void Service()
    {
        uint8_t buffer[65536];
        for (;;)
        {
            sockaddr_in source{};
            socklen_t length = sizeof(source);
            const ssize_t n = ::recvfrom(control_, buffer, sizeof(buffer), 0,
                                         reinterpret_cast<sockaddr*>(&source), &length);
            if (n <= 0)
            {
                break;
            }
            HandleControl(buffer, static_cast<size_t>(n), source);
        }
        for (;;)
        {
            const ssize_t n = ::recv(tracking_, buffer, sizeof(buffer), 0);
            if (n <= 0)
            {
                break;
            }
            std::lock_guard<std::mutex> lock(mutex_);
            trackingSizes.push_back(static_cast<size_t>(n));
            if (static_cast<size_t>(n) >= sizeof(protocol::TrackingPacket))
            {
                protocol::TrackingPacket packet;
                std::memcpy(&packet, buffer, sizeof(packet));
                trackingTimestamps.push_back(packet.timestampNs);
            }
        }
    }

    void SendAnnounceTo(const sockaddr_in& destination)
    {
        ::sendto(control_, &announce_, sizeof(announce_), 0,
                 reinterpret_cast<const sockaddr*>(&destination), sizeof(destination));
    }

    void SendControlToClient(const void* data, size_t size)
    {
        if (haveClient_)
        {
            ::sendto(control_, data, size, 0, reinterpret_cast<const sockaddr*>(&clientControl_),
                     sizeof(clientControl_));
        }
    }

    void SendUnsolicitedAnnounce() { SendControlToClient(&announce_, sizeof(announce_)); }

    void SendVideoDatagram(const Bytes& datagram, uint16_t clientVideoPort,
                           const char* clientAddress = "127.0.0.1")
    {
        sockaddr_in destination{};
        destination.sin_family = AF_INET;
        destination.sin_port = htons(clientVideoPort);
        inet_pton(AF_INET, clientAddress, &destination.sin_addr);
        ::sendto(video_, datagram.data(), datagram.size(), 0,
                 reinterpret_cast<const sockaddr*>(&destination), sizeof(destination));
    }

    // Sends each NAL of a frame separately, the way StreamingServer does.
    void SendFrame(const std::vector<Bytes>& nals, uint32_t frameIndex, uint8_t codec,
                   bool keyframe, int64_t ptsNs, uint16_t clientVideoPort,
                   const std::function<bool(const Datagram&)>& keep = {})
    {
        for (const Bytes& nal : nals)
        {
            for (const Datagram& d : Packetize(nal, frameIndex, codec, keyframe, ptsNs))
            {
                if (!keep || keep(d))
                {
                    SendVideoDatagram(d.bytes, clientVideoPort);
                }
            }
        }
    }

    // Recorded traffic (guarded; tests read after pumping).
    std::mutex mutex_;
    std::vector<protocol::ClientConnect> connects;
    std::vector<protocol::RequestKeyframe> keyframeRequests;
    int discoveryRequests = 0;
    int disconnects = 0;
    std::vector<size_t> trackingSizes;
    std::vector<int64_t> trackingTimestamps;
    bool replyToDiscovery = true;

private:
    void HandleControl(const uint8_t* data, size_t size, const sockaddr_in& source)
    {
        std::lock_guard<std::mutex> lock(mutex_);
        switch (data[0])
        {
        case 0x04: // DiscoveryRequest
            ++discoveryRequests;
            if (replyToDiscovery)
            {
                ::sendto(control_, &announce_, sizeof(announce_), 0,
                         reinterpret_cast<const sockaddr*>(&source), sizeof(source));
            }
            break;
        case 0x02: // ClientConnect
            if (size >= protocol::CLIENT_CONNECT_BASE_SIZE)
            {
                protocol::ClientConnect connect{};
                std::memcpy(&connect, data, std::min(size, sizeof(connect)));
                connects.push_back(connect);
                clientControl_ = source;
                haveClient_ = true;
            }
            break;
        case 0x03:
            ++disconnects;
            break;
        case 0x83:
            if (size >= sizeof(protocol::RequestKeyframe))
            {
                protocol::RequestKeyframe request;
                std::memcpy(&request, data, sizeof(request));
                keyframeRequests.push_back(request);
            }
            break;
        default:
            break;
        }
    }

    std::string address_;
    int control_ = -1;
    int tracking_ = -1;
    int video_ = -1;
    protocol::ServerAnnounce announce_{};
    sockaddr_in clientControl_{};
    bool haveClient_ = false;
};

// Polls the session and the host until `done` or the timeout.
inline bool PumpUntil(Session& session, FakeHost& host, const std::function<bool()>& done,
                      int timeoutMs = 2000)
{
    const int64_t deadline = NowNs() + static_cast<int64_t>(timeoutMs) * 1'000'000;
    while (NowNs() < deadline)
    {
        session.Poll(2);
        host.Service();
        if (done())
        {
            return true;
        }
    }
    return done();
}

} // namespace oxr::frame::test
