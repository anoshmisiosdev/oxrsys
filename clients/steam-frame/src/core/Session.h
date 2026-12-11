// SPDX-License-Identifier: MPL-2.0
//
// OXRSys streaming session over the network (UDP) transport: discovery, handshake, video receive,
// keyframe recovery, timeouts and reconnect. Single threaded: one thread calls Poll() in a loop.
// SendTracking() and RequestKeyframe() may be called from other threads.

#pragma once

#include <oxrsys/protocol/Protocol.h>

#include <atomic>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "Bitstream.h"
#include "Discovery.h"
#include "Messages.h"
#include "PacketReceiver.h"
#include "VideoReassembler.h"

namespace oxr::frame
{

struct SessionConfig
{
    // Hosts probed with unicast discovery requests (e.g. the Mac's USB-network or Wi-Fi address).
    std::vector<std::string> hosts;
    bool listenForBroadcasts = true;
    // Ask every attached network without configuration: a directed broadcast per interface every
    // discovery interval, and a unicast sweep of small subnets every sweep interval.
    bool autoDiscover = true;
    int64_t sweepIntervalNs = 3'000'000'000;
    // When the first answer arrives over Wi-Fi while a wired/USB link is up, wait this long for
    // the host to answer over the cable too (far less packet loss) before settling for Wi-Fi.
    int64_t preferWiredWaitNs = 1'500'000'000;
    InterfaceLister interfaceLister; // empty = the machine's interfaces (tests inject fakes)
    uint16_t discoveryPort = protocol::DISCOVERY_PORT;
    uint16_t videoPort = protocol::VIDEO_PORT; // the host always sends video to this port
    uint16_t audioPort = protocol::AUDIO_PORT;
    uint16_t controlPort = protocol::CONTROL_PORT;
    std::string bindAddress = "0.0.0.0";
    ClientConnectParams connect;
    int64_t discoveryIntervalNs = 1'000'000'000;
    int64_t noVideoTimeoutNs = 5'000'000'000;      // after ClientConnect
    int64_t videoStallTimeoutNs = 2'000'000'000;   // no access unit after video started
    int64_t decodeStallKeyframeNs = 200'000'000;   // ask for an IDR after this long without one
    int64_t reannounceGraceNs = 3'000'000'000;     // ignore our host's broadcasts this long
    // Each request makes the host send a full IDR - the biggest burst there is. Asking every 100 ms
    // while the previous IDR is still in flight fed a loss -> IDR -> loss loop on the Frame.
    int64_t keyframeMinIntervalNs = 500'000'000;
    size_t socketReceiveBufferBytes = 4u * 1024u * 1024u;
};

struct SessionCallbacks
{
    std::function<void(const ParsedAnnounce& announce, const std::string& host)> onConnected;
    std::function<void(const std::string& reason)> onDisconnected;
    // Complete, decodable-in-order access units. Gated: after any loss - a dropped unit, a gap in
    // frame numbering or a keyframe missing parameter sets - nothing until the next keyframe.
    std::function<void(AccessUnit&& unit)> onAccessUnit;
    std::function<void(const ReceivedRenderPose& pose)> onRenderPose;
    // Interleaved float32 PCM.
    std::function<void(const protocol::AudioPacketHeader& header, const float* samples,
                       size_t frameCount)>
        onAudio;
};

struct SessionStats
{
    uint64_t connects = 0;
    uint64_t disconnects = 0;
    uint64_t announcesIgnored = 0;
    uint64_t foreignDatagrams = 0; // video/control from an address that is not our host
    uint64_t accessUnits = 0;
    uint64_t droppedUntilKeyframe = 0;
    uint64_t keyframeRequests = 0;
    uint64_t trackingSent = 0;
    uint64_t trackingSendErrors = 0;
    uint64_t audioPackets = 0;
    uint64_t audioMalformed = 0;
    uint64_t discoveryProbesSent = 0;
    bool connectedOverWire = false; // the current host is reached over a wired/USB link
    size_t videoReceiveBufferBytes = 0; // what the kernel granted for the video socket
    // Video receive thread, for the current connection:
    uint64_t videoKernelDrops = 0;  // datagrams the kernel dropped (its buffer was full)
    uint64_t videoQueueDrops = 0;   // datagrams dropped from our own queue (session too slow)
    size_t videoQueueHighWater = 0; // most datagrams waiting at once
};

class Session
{
public:
    enum class State
    {
        Stopped,
        Discovering,
        Streaming, // ClientConnect sent; may not have video yet
    };

    using Clock = std::function<int64_t()>;

    Session(SessionConfig config, SessionCallbacks callbacks, Clock clock = {});
    ~Session();

    Session(const Session&) = delete;
    Session& operator=(const Session&) = delete;

    // Opens the discovery/control sockets. False if they cannot be bound.
    bool Start(std::string* error);
    // Sends a disconnect if connected and closes everything.
    void Stop();

    // Waits up to timeoutMs for network activity and processes it plus timers.
    void Poll(int timeoutMs);

    void SendTracking(const protocol::TrackingPacket& packet);
    void RequestKeyframe(uint32_t reasonFlags, uint32_t detail);

    State GetState() const { return state_.load(); }
    std::string GetHost() const;
    const ReassemblerStats& GetReassemblerStats() const { return reassembler_.GetStats(); }
    const AssemblerStats& GetAssemblerStats() const { return assembler_.GetStats(); }
    SessionStats GetStats() const;

    // Forces a reconnect (e.g. the app's decoder failed).
    void Reconnect(const std::string& reason);

private:
    struct Socket;

    void HandleDiscoveryDatagram(const uint8_t* data, size_t size, uint32_t sourceAddress);
    void HandleControlDatagram(const uint8_t* data, size_t size, uint32_t sourceAddress);
    void HandleVideoDatagram(const uint8_t* data, size_t size, uint32_t sourceAddress, int64_t now);
    void HandleAudioDatagram(const uint8_t* data, size_t size, uint32_t sourceAddress);
    void OnAnnounce(const ParsedAnnounce& announce, uint32_t sourceAddress);
    bool Connect(const ParsedAnnounce& announce, uint32_t hostAddress);
    void Disconnect(const std::string& reason, bool notifyHost);
    void SendDiscoveryRequests(int64_t now);
    void SendControl(const void* data, size_t size);
    void FlushKeyframeRequest(int64_t now);
    void CheckTimers(int64_t now);
    void DrainVideoQueue();
    void OnAccessUnit(AccessUnit&& unit);
    int64_t Now() const;

    SessionConfig config_;
    SessionCallbacks callbacks_;
    Clock clock_;
    std::atomic<State> state_{State::Stopped};

    std::unique_ptr<Socket> discovery_;
    std::unique_ptr<Socket> control_;
    std::unique_ptr<Socket> video_;
    std::unique_ptr<Socket> audio_;
    std::unique_ptr<Socket> tracking_;
    // Reads video_ on its own thread; stopped before video_ is closed. Null = read video_ here.
    std::unique_ptr<PacketReceiver> videoReceiver_;
    uint64_t videoReceiverGeneration_ = 0;
    PacketReceiver::Batch videoBatch_;
    std::mutex sendMutex_; // guards tracking_/control_ sends and host_ against other threads

    uint32_t hostAddress_ = 0; // network byte order
    uint16_t trackingPort_ = 0;
    std::vector<uint32_t> probeAddresses_; // resolved config_.hosts

    VideoReassembler reassembler_;
    AccessUnitAssembler assembler_;
    KeyframeRequestLimiter keyframeLimiter_;
    std::mutex keyframeMutex_;
    uint32_t externalKeyframeReasons_ = 0;
    uint32_t externalKeyframeDetail_ = 0;
    bool pendingReconnect_ = false; // set from other threads, handled in Poll()
    std::string pendingReconnectReason_;

    bool needKeyframe_ = true;
    bool haveLastFrame_ = false;
    uint32_t lastFrameIndex_ = 0; // of the last access unit passed on
    int64_t connectTimeNs_ = 0;
    int64_t lastDiscoveryNs_ = 0;
    int64_t lastSweepNs_ = 0;
    bool haveCandidate_ = false; // a Wi-Fi answer held while waiting for a wired one
    ParsedAnnounce candidate_;
    uint32_t candidateAddress_ = 0;
    int64_t candidateDeadlineNs_ = 0;
    int64_t firstVideoNs_ = 0;
    int64_t lastVideoPacketNs_ = 0;
    int64_t lastAccessUnitNs_ = 0;
    int64_t lastKeyframeNs_ = 0;

    mutable std::mutex statsMutex_;
    SessionStats stats_;
};

} // namespace oxr::frame
