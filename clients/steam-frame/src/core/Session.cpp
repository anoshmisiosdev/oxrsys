// SPDX-License-Identifier: MPL-2.0

#include "Session.h"

#include <arpa/inet.h>
#include <fcntl.h>
#include <netdb.h>
#include <netinet/in.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cstring>

#include "Log.h"

namespace oxr::frame
{
namespace
{
constexpr size_t kDatagramBufferSize = 65536;
constexpr int kMaxDatagramsPerSocketPerPoll = 512;

int64_t SteadyNowNs()
{
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
               std::chrono::steady_clock::now().time_since_epoch())
        .count();
}

std::string AddressToString(uint32_t networkOrderAddress)
{
    in_addr address{};
    address.s_addr = networkOrderAddress;
    char text[INET_ADDRSTRLEN] = {};
    inet_ntop(AF_INET, &address, text, sizeof(text));
    return text;
}

StreamCodec ToStreamCodec(uint8_t codec)
{
    return codec == static_cast<uint8_t>(protocol::VideoCodec::H264) ? StreamCodec::H264
                                                                      : StreamCodec::H265;
}
} // namespace

struct Session::Socket
{
    int fd = -1;

    ~Socket()
    {
        if (fd >= 0)
        {
            ::close(fd);
        }
    }

    static std::unique_ptr<Socket> OpenUdp(const std::string& bindAddress, uint16_t port,
                                           bool reuse, bool broadcast, size_t receiveBuffer,
                                           std::string* error)
    {
        auto socket = std::make_unique<Socket>();
        socket->fd = ::socket(AF_INET, SOCK_DGRAM, 0);
        if (socket->fd < 0)
        {
            *error = std::string("socket: ") + std::strerror(errno);
            return nullptr;
        }
        const int flags = ::fcntl(socket->fd, F_GETFL, 0);
        ::fcntl(socket->fd, F_SETFL, flags | O_NONBLOCK);
        ::fcntl(socket->fd, F_SETFD, FD_CLOEXEC);
        const int one = 1;
        if (reuse)
        {
            ::setsockopt(socket->fd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
#ifdef SO_REUSEPORT
            ::setsockopt(socket->fd, SOL_SOCKET, SO_REUSEPORT, &one, sizeof(one));
#endif
        }
        if (broadcast)
        {
            ::setsockopt(socket->fd, SOL_SOCKET, SO_BROADCAST, &one, sizeof(one));
        }
        if (receiveBuffer > 0)
        {
            const int size = static_cast<int>(std::min<size_t>(receiveBuffer, 64u << 20));
#ifdef SO_RCVBUFFORCE
            // Linux caps SO_RCVBUF at net.core.rmem_max (~208 KiB by default); the FORCE variant
            // ignores the cap when we are privileged. Harmless otherwise.
            if (::setsockopt(socket->fd, SOL_SOCKET, SO_RCVBUFFORCE, &size, sizeof(size)) != 0)
#endif
            {
                ::setsockopt(socket->fd, SOL_SOCKET, SO_RCVBUF, &size, sizeof(size));
            }
        }
        sockaddr_in address{};
        address.sin_family = AF_INET;
        address.sin_port = htons(port);
        if (inet_pton(AF_INET, bindAddress.c_str(), &address.sin_addr) != 1)
        {
            *error = "invalid bind address " + bindAddress;
            return nullptr;
        }
        if (::bind(socket->fd, reinterpret_cast<sockaddr*>(&address), sizeof(address)) != 0)
        {
            *error = "bind " + bindAddress + ":" + std::to_string(port) + ": " +
                     std::strerror(errno);
            return nullptr;
        }
        return socket;
    }

    // Receive buffer the kernel actually granted (Linux reports twice the usable size).
    size_t ReceiveBufferBytes() const
    {
        int value = 0;
        socklen_t length = sizeof(value);
        if (::getsockopt(fd, SOL_SOCKET, SO_RCVBUF, &value, &length) != 0 || value < 0)
        {
            return 0;
        }
#if defined(__linux__)
        return static_cast<size_t>(value) / 2;
#else
        return static_cast<size_t>(value);
#endif
    }

    bool SendTo(const void* data, size_t size, uint32_t address, uint16_t port) const
    {
        sockaddr_in destination{};
        destination.sin_family = AF_INET;
        destination.sin_port = htons(port);
        destination.sin_addr.s_addr = address;
        const ssize_t sent = ::sendto(fd, data, size, 0,
                                      reinterpret_cast<const sockaddr*>(&destination),
                                      sizeof(destination));
        return sent == static_cast<ssize_t>(size);
    }

    // Returns bytes received, 0 when nothing is pending, -1 on error.
    ssize_t Receive(uint8_t* buffer, size_t capacity, uint32_t* sourceAddress) const
    {
        sockaddr_in source{};
        socklen_t length = sizeof(source);
        const ssize_t received = ::recvfrom(fd, buffer, capacity, 0,
                                            reinterpret_cast<sockaddr*>(&source), &length);
        if (received < 0)
        {
            return (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR) ? 0 : -1;
        }
        *sourceAddress = source.sin_addr.s_addr;
        return received == 0 ? -2 : received; // -2: empty datagram (valid but ignorable)
    }
};

Session::Session(SessionConfig config, SessionCallbacks callbacks, Clock clock)
    : config_(std::move(config)), callbacks_(std::move(callbacks)), clock_(std::move(clock)),
      reassembler_(
          [this](const ReassembledNal& nal) {
              assembler_.Push(nal.data, nal.size, nal.frameIndex, nal.presentationTimeNs,
                              nal.receiveTimeNs, ToStreamCodec(nal.codec),
                              (nal.flags & protocol::VIDEO_FLAG_KEYFRAME) != 0);
          },
          [this](const ReceivedRenderPose& pose) {
              if (callbacks_.onRenderPose)
              {
                  callbacks_.onRenderPose(pose);
              }
          },
          [this](uint32_t, uint32_t received, uint32_t total) {
              needKeyframe_ = true;
              protocol::RequestKeyframe request;
              if (keyframeLimiter_.Request(protocol::KEYFRAME_REASON_FRAME_LOSS,
                                           total - received, Now(), &request))
              {
                  SendControl(&request, sizeof(request));
                  std::lock_guard<std::mutex> lock(statsMutex_);
                  ++stats_.keyframeRequests;
              }
          }),
      assembler_([this](AccessUnit&& unit) { OnAccessUnit(std::move(unit)); }),
      keyframeLimiter_(config_.keyframeMinIntervalNs)
{
}

Session::~Session() { Stop(); }

int64_t Session::Now() const { return clock_ ? clock_() : SteadyNowNs(); }

std::string Session::GetHost() const
{
    return hostAddress_ ? AddressToString(hostAddress_) : std::string();
}

SessionStats Session::GetStats() const
{
    std::lock_guard<std::mutex> lock(statsMutex_);
    return stats_;
}

bool Session::Start(std::string* error)
{
    std::string localError;
    std::string& message = error ? *error : localError;
    if (state_ != State::Stopped)
    {
        message = "already started";
        return false;
    }
    if (config_.listenForBroadcasts)
    {
        discovery_ = Socket::OpenUdp(config_.bindAddress, config_.discoveryPort, true, true, 0,
                                     &message);
        if (!discovery_)
        {
            return false;
        }
    }
    {
        std::lock_guard<std::mutex> lock(sendMutex_);
        control_ = Socket::OpenUdp(config_.bindAddress, 0, false, true, 0, &message);
    }
    if (!control_)
    {
        discovery_.reset();
        return false;
    }

    probeAddresses_.clear();
    for (const std::string& host : config_.hosts)
    {
        in_addr address{};
        if (inet_pton(AF_INET, host.c_str(), &address) == 1)
        {
            probeAddresses_.push_back(address.s_addr);
            continue;
        }
        addrinfo hints{};
        hints.ai_family = AF_INET;
        hints.ai_socktype = SOCK_DGRAM;
        addrinfo* result = nullptr;
        if (getaddrinfo(host.c_str(), nullptr, &hints, &result) == 0 && result)
        {
            for (addrinfo* it = result; it; it = it->ai_next)
            {
                probeAddresses_.push_back(
                    reinterpret_cast<sockaddr_in*>(it->ai_addr)->sin_addr.s_addr);
            }
            freeaddrinfo(result);
        }
        else
        {
            OXRF_LOGW("cannot resolve host '%s'", host.c_str());
        }
    }
    if (!config_.listenForBroadcasts && !config_.autoDiscover && probeAddresses_.empty())
    {
        message = "discovery is off and there is no resolvable host to probe";
        Stop();
        return false;
    }

    state_ = State::Discovering;
    lastDiscoveryNs_ = 0;
    OXRF_LOGI("looking for an OXRSys host (broadcasts %s, network scan %s, %zu fixed host(s))",
              config_.listenForBroadcasts ? "on" : "off", config_.autoDiscover ? "on" : "off",
              probeAddresses_.size());
    return true;
}

void Session::Stop()
{
    if (state_ == State::Streaming)
    {
        Disconnect("stopped", true);
    }
    std::lock_guard<std::mutex> lock(sendMutex_);
    discovery_.reset();
    control_.reset();
    videoReceiver_.reset();
    video_.reset();
    audio_.reset();
    tracking_.reset();
    hostAddress_ = 0;
    state_ = State::Stopped;
}

void Session::SendControl(const void* data, size_t size)
{
    std::lock_guard<std::mutex> lock(sendMutex_);
    if (control_ && hostAddress_)
    {
        control_->SendTo(data, size, hostAddress_, config_.controlPort);
    }
}

void Session::SendDiscoveryRequests(int64_t now)
{
    const std::vector<uint8_t> request = BuildDiscoveryRequest();
    DiscoveryTargets targets;
    const bool sweep = config_.autoDiscover &&
                       (lastSweepNs_ == 0 || now - lastSweepNs_ >= config_.sweepIntervalNs);
    if (config_.autoDiscover)
    {
        // Re-read every time: links come and go (USB network plugged in, Wi-Fi joined).
        targets = BuildDiscoveryTargets(config_.interfaceLister ? config_.interfaceLister()
                                                                : ListLocalInterfaces());
    }
    if (sweep)
    {
        lastSweepNs_ = now;
    }
    uint64_t sent = 0;
    {
        std::lock_guard<std::mutex> lock(sendMutex_);
        if (!control_)
        {
            return;
        }
        auto send = [&](uint32_t networkOrderAddress) {
            if (control_->SendTo(request.data(), request.size(), networkOrderAddress, config_.controlPort))
            {
                ++sent;
            }
        };
        for (uint32_t address : probeAddresses_)
        {
            send(address);
        }
        if (config_.listenForBroadcasts)
        {
            send(htonl(INADDR_BROADCAST));
        }
        for (uint32_t broadcast : targets.broadcasts)
        {
            send(htonl(broadcast));
        }
        if (sweep)
        {
            for (uint32_t host : targets.sweep)
            {
                send(htonl(host));
            }
        }
    }
    std::lock_guard<std::mutex> lock(statsMutex_);
    stats_.discoveryProbesSent += sent;
}

void Session::SendTracking(const protocol::TrackingPacket& packet)
{
    std::lock_guard<std::mutex> lock(sendMutex_);
    if (!tracking_ || !hostAddress_ || state_ != State::Streaming)
    {
        return;
    }
    const bool ok = tracking_->SendTo(&packet, sizeof(packet), hostAddress_, trackingPort_);
    std::lock_guard<std::mutex> statsLock(statsMutex_);
    if (ok)
    {
        ++stats_.trackingSent;
    }
    else
    {
        ++stats_.trackingSendErrors;
    }
}

void Session::RequestKeyframe(uint32_t reasonFlags, uint32_t detail)
{
    std::lock_guard<std::mutex> lock(keyframeMutex_);
    externalKeyframeReasons_ |= reasonFlags;
    externalKeyframeDetail_ = std::max(externalKeyframeDetail_, detail);
}

void Session::Reconnect(const std::string& reason)
{
    std::lock_guard<std::mutex> lock(keyframeMutex_);
    pendingReconnect_ = true;
    pendingReconnectReason_ = reason;
}

bool Session::Connect(const ParsedAnnounce& announce, uint32_t hostAddress)
{
    std::string error;
    auto video = Socket::OpenUdp(config_.bindAddress, config_.videoPort, true, false,
                                 config_.socketReceiveBufferBytes, &error);
    if (!video)
    {
        OXRF_LOGE("cannot listen for video: %s", error.c_str());
        return false;
    }
    const size_t granted = video->ReceiveBufferBytes();
    {
        std::lock_guard<std::mutex> lock(statsMutex_);
        stats_.videoReceiveBufferBytes = granted;
    }
    if (granted > 0 && granted < config_.socketReceiveBufferBytes / 2)
    {
        // Fine: the video receive thread drains the socket into its own large queue. Kernel drops
        // (if the thread is starved) are counted in SessionStats::videoKernelDrops.
        OXRF_LOGI("kernel video receive buffer is %zu KiB (wanted %zu KiB); the receive thread's "
                  "queue covers bursts",
                  granted / 1024, config_.socketReceiveBufferBytes / 1024);
    }
    std::unique_ptr<Socket> audio;
    ClientConnectParams params = config_.connect;
    if (params.audioOutput)
    {
        audio = Socket::OpenUdp(config_.bindAddress, config_.audioPort, true, false,
                                1u << 20, &error);
        if (!audio)
        {
            OXRF_LOGW("headset audio disabled: %s", error.c_str());
            params.audioOutput = false;
        }
    }
    auto tracking = Socket::OpenUdp(config_.bindAddress, 0, false, false, 0, &error);
    if (!tracking)
    {
        OXRF_LOGE("cannot open the tracking socket: %s", error.c_str());
        return false;
    }

    reassembler_.Reset();
    assembler_.Reset();
    keyframeLimiter_.Reset();
    needKeyframe_ = true;
    haveLastFrame_ = false; // the host restarts frame numbering for every client
    const int64_t now = Now();
    connectTimeNs_ = now;
    firstVideoNs_ = 0;
    lastVideoPacketNs_ = 0;
    lastAccessUnitNs_ = 0;
    lastKeyframeNs_ = 0;
    videoReceiver_.reset();
    {
        std::lock_guard<std::mutex> lock(sendMutex_);
        video_ = std::move(video);
        audio_ = std::move(audio);
        tracking_ = std::move(tracking);
        hostAddress_ = hostAddress;
        trackingPort_ = announce.announce.trackingPort;
        state_ = State::Streaming;
    }
    videoReceiver_ = std::make_unique<PacketReceiver>(video_->fd);
    ++videoReceiverGeneration_;
    if (!videoReceiver_->Start())
    {
        OXRF_LOGW("cannot start the video receive thread; reading the socket directly");
        videoReceiver_.reset();
    }

    const protocol::ClientConnect connect = BuildClientConnect(params);
    SendControl(&connect, sizeof(connect));
    {
        std::lock_guard<std::mutex> lock(statsMutex_);
        ++stats_.connects;
    }
    const std::string host = AddressToString(hostAddress);
    OXRF_LOGI("connected to '%s' at %s (stream %ux%u, %u Hz)", announce.serverName.c_str(),
              host.c_str(), announce.encodedWidth, announce.encodedHeight,
              announce.announce.refreshRateHz);
    if (callbacks_.onConnected)
    {
        callbacks_.onConnected(announce, host);
    }
    return true;
}

void Session::Disconnect(const std::string& reason, bool notifyHost)
{
    if (state_ != State::Streaming)
    {
        return;
    }
    if (notifyHost)
    {
        const std::vector<uint8_t> bye = BuildDisconnect();
        SendControl(bye.data(), bye.size());
    }
    {
        std::lock_guard<std::mutex> lock(sendMutex_);
        videoReceiver_.reset();
    video_.reset();
        audio_.reset();
        tracking_.reset();
        hostAddress_ = 0;
        trackingPort_ = 0;
        state_ = State::Discovering;
    }
    reassembler_.Reset();
    assembler_.Reset();
    needKeyframe_ = true;
    lastDiscoveryNs_ = 0;
    lastSweepNs_ = 0;
    {
        std::lock_guard<std::mutex> lock(statsMutex_);
        ++stats_.disconnects;
    }
    OXRF_LOGW("disconnected: %s", reason.c_str());
    if (callbacks_.onDisconnected)
    {
        callbacks_.onDisconnected(reason);
    }
}

void Session::OnAnnounce(const ParsedAnnounce& announce, uint32_t sourceAddress)
{
    const int64_t now = Now();
    if (state_ == State::Discovering)
    {
        const std::vector<LocalInterface> interfaces =
            config_.interfaceLister ? config_.interfaceLister() : ListLocalInterfaces();
        const LinkKind link = LinkKindFor(ntohl(sourceAddress), interfaces);
        const bool wired = link == LinkKind::Wired;
        // Only a host answering over Wi-Fi is held back; one reached through a router (unknown
        // link) is used right away.
        if (link == LinkKind::Wireless && config_.preferWiredWaitNs > 0 && HasWiredLink(interfaces))
        {
            if (!haveCandidate_)
            {
                haveCandidate_ = true;
                candidate_ = announce;
                candidateAddress_ = sourceAddress;
                candidateDeadlineNs_ = now + config_.preferWiredWaitNs;
                OXRF_LOGI("host answered over Wi-Fi; waiting briefly for it on the wired/USB link");
            }
            return;
        }
        haveCandidate_ = false;
        {
            std::lock_guard<std::mutex> lock(statsMutex_);
            stats_.connectedOverWire = wired;
        }
        Connect(announce, sourceAddress);
        return;
    }
    if (state_ == State::Streaming && sourceAddress == hostAddress_ &&
        now - connectTimeNs_ >= config_.reannounceGraceNs &&
        (lastVideoPacketNs_ == 0 || now - lastVideoPacketNs_ > 1'000'000'000))
    {
        // The host only advertises while it has no client: it has dropped us.
        Disconnect("host is advertising again (it dropped this client)", false);
        Connect(announce, sourceAddress);
        return;
    }
    std::lock_guard<std::mutex> lock(statsMutex_);
    ++stats_.announcesIgnored;
}

void Session::HandleDiscoveryDatagram(const uint8_t* data, size_t size, uint32_t sourceAddress)
{
    ParsedAnnounce announce;
    const AnnounceError error = ParseServerAnnounce(data, size, &announce);
    if (error != AnnounceError::None)
    {
        OXRF_LOGD("ignoring discovery datagram from %s: %s",
                  AddressToString(sourceAddress).c_str(), AnnounceErrorName(error));
        return;
    }
    OnAnnounce(announce, sourceAddress);
}

void Session::HandleControlDatagram(const uint8_t* data, size_t size, uint32_t sourceAddress)
{
    if (size == 0)
    {
        return;
    }
    if (data[0] == static_cast<uint8_t>(protocol::MessageType::ServerAnnounce))
    {
        HandleDiscoveryDatagram(data, size, sourceAddress);
        return;
    }
    if (state_ != State::Streaming || sourceAddress != hostAddress_)
    {
        std::lock_guard<std::mutex> lock(statsMutex_);
        ++stats_.foreignDatagrams;
        return;
    }
    if (data[0] == static_cast<uint8_t>(protocol::MessageType::ServerDisconnect))
    {
        Disconnect("host closed the session", false);
    }
    // BitrateUpdate / StreamConfigUpdate / Haptics: not advertised or not needed; ignored.
}

void Session::HandleVideoDatagram(const uint8_t* data, size_t size, uint32_t sourceAddress,
                                  int64_t now)
{
    if (sourceAddress != hostAddress_)
    {
        std::lock_guard<std::mutex> lock(statsMutex_);
        ++stats_.foreignDatagrams;
        return;
    }
    lastVideoPacketNs_ = now;
    if (firstVideoNs_ == 0)
    {
        firstVideoNs_ = now;
    }
    reassembler_.OnDatagram(data, size, now);
}

void Session::HandleAudioDatagram(const uint8_t* data, size_t size, uint32_t sourceAddress)
{
    if (sourceAddress != hostAddress_)
    {
        std::lock_guard<std::mutex> lock(statsMutex_);
        ++stats_.foreignDatagrams;
        return;
    }
    protocol::AudioPacketHeader header;
    if (size < sizeof(header))
    {
        std::lock_guard<std::mutex> lock(statsMutex_);
        ++stats_.audioMalformed;
        return;
    }
    std::memcpy(&header, data, sizeof(header));
    const uint64_t expected = static_cast<uint64_t>(header.frameCount) * header.channels * 4u;
    const bool valid = header.format == static_cast<uint16_t>(protocol::AudioSampleFormat::Float32) &&
                       header.channels >= 1 && header.channels <= 8 && header.frameCount > 0 &&
                       header.payloadSize == expected &&
                       expected <= size - sizeof(header) && header.sampleRateHz >= 8000 &&
                       header.sampleRateHz <= 192000;
    {
        std::lock_guard<std::mutex> lock(statsMutex_);
        if (!valid)
        {
            ++stats_.audioMalformed;
            return;
        }
        ++stats_.audioPackets;
    }
    if (callbacks_.onAudio)
    {
        std::vector<float> samples(static_cast<size_t>(header.frameCount) * header.channels);
        std::memcpy(samples.data(), data + sizeof(header), static_cast<size_t>(expected));
        callbacks_.onAudio(header, samples.data(), header.frameCount);
    }
}

void Session::OnAccessUnit(AccessUnit&& unit)
{
    const int64_t now = Now();
    if (!unit.keyframe && haveLastFrame_ && !unit.continuationSlice &&
        unit.frameIndex != lastFrameIndex_ + 1)
    {
        // The host numbers every frame it sends consecutively: a gap means a whole frame (e.g. a
        // small P-frame and its parity) vanished without a partial-unit loss to report.
        if (static_cast<int32_t>(unit.frameIndex - lastFrameIndex_) <= 0)
        {
            return; // duplicate or reordered old frame
        }
        needKeyframe_ = true;
    }
    if (unit.irapMissingParameterSets)
    {
        needKeyframe_ = true;
    }
    if (needKeyframe_ && !unit.keyframe)
    {
        {
            std::lock_guard<std::mutex> lock(statsMutex_);
            ++stats_.droppedUntilKeyframe;
        }
        protocol::RequestKeyframe request;
        if (keyframeLimiter_.Request(protocol::KEYFRAME_REASON_FRAME_LOSS, 0, now, &request))
        {
            SendControl(&request, sizeof(request));
            std::lock_guard<std::mutex> lock(statsMutex_);
            ++stats_.keyframeRequests;
        }
        return;
    }
    if (unit.keyframe)
    {
        needKeyframe_ = false;
        lastKeyframeNs_ = now;
    }
    haveLastFrame_ = true;
    lastFrameIndex_ = unit.frameIndex;
    lastAccessUnitNs_ = now;
    {
        std::lock_guard<std::mutex> lock(statsMutex_);
        ++stats_.accessUnits;
    }
    if (callbacks_.onAccessUnit)
    {
        callbacks_.onAccessUnit(std::move(unit));
    }
}

void Session::FlushKeyframeRequest(int64_t now)
{
    uint32_t reasons = 0;
    uint32_t detail = 0;
    {
        std::lock_guard<std::mutex> lock(keyframeMutex_);
        reasons = externalKeyframeReasons_;
        detail = externalKeyframeDetail_;
        externalKeyframeReasons_ = 0;
        externalKeyframeDetail_ = 0;
    }
    protocol::RequestKeyframe request;
    bool send = false;
    if (reasons != 0)
    {
        needKeyframe_ = true;
        send = keyframeLimiter_.Request(reasons, detail, now, &request);
    }
    else
    {
        send = keyframeLimiter_.Poll(now, &request);
    }
    if (send)
    {
        SendControl(&request, sizeof(request));
        std::lock_guard<std::mutex> lock(statsMutex_);
        ++stats_.keyframeRequests;
    }
}

void Session::CheckTimers(int64_t now)
{
    bool reconnect = false;
    std::string reconnectReason;
    {
        std::lock_guard<std::mutex> lock(keyframeMutex_);
        if (pendingReconnect_)
        {
            reconnect = true;
            reconnectReason = pendingReconnectReason_;
            pendingReconnect_ = false;
        }
    }
    if (reconnect && state_ == State::Streaming)
    {
        Disconnect(reconnectReason, true);
    }

    if (state_ == State::Discovering)
    {
        if (haveCandidate_ && now >= candidateDeadlineNs_)
        {
            haveCandidate_ = false;
            {
                std::lock_guard<std::mutex> lock(statsMutex_);
                stats_.connectedOverWire = false;
            }
            Connect(candidate_, candidateAddress_);
            return;
        }
        if (lastDiscoveryNs_ == 0 || now - lastDiscoveryNs_ >= config_.discoveryIntervalNs)
        {
            lastDiscoveryNs_ = now;
            SendDiscoveryRequests(now);
        }
        return;
    }
    if (state_ != State::Streaming)
    {
        return;
    }
    if (firstVideoNs_ == 0)
    {
        if (now - connectTimeNs_ > config_.noVideoTimeoutNs)
        {
            Disconnect("no video from the host", true);
        }
        return;
    }
    const int64_t lastProgress = std::max(lastAccessUnitNs_, firstVideoNs_);
    if (now - lastProgress > config_.videoStallTimeoutNs)
    {
        Disconnect("video stalled", true);
        return;
    }
    if (now - lastProgress > config_.decodeStallKeyframeNs)
    {
        RequestKeyframe(protocol::KEYFRAME_REASON_DECODE_STALL,
                        static_cast<uint32_t>((now - lastProgress) / 1'000'000));
    }
    FlushKeyframeRequest(now);
}

void Session::DrainVideoQueue()
{
    if (!videoReceiver_)
    {
        return;
    }
    const uint64_t generation = videoReceiverGeneration_;
    videoBatch_.Clear();
    videoReceiver_->Take(videoBatch_, 4096);
    const PacketReceiver::Stats receiverStats = videoReceiver_->GetStats();
    {
        std::lock_guard<std::mutex> lock(statsMutex_);
        stats_.videoKernelDrops = receiverStats.kernelDrops;
        stats_.videoQueueDrops = receiverStats.queueDrops;
        stats_.videoQueueHighWater = receiverStats.maxQueued;
    }
    size_t offset = 0;
    for (size_t i = 0; i < videoBatch_.sizes.size(); ++i)
    {
        // A handler may disconnect or reconnect: drop what belonged to the old connection.
        if (!videoReceiver_ || videoReceiverGeneration_ != generation)
        {
            break;
        }
        HandleVideoDatagram(videoBatch_.data.data() + offset, videoBatch_.sizes[i], videoBatch_.sources[i], Now());
        offset += videoBatch_.sizes[i];
    }
}

void Session::Poll(int timeoutMs)
{
    if (state_ == State::Stopped)
    {
        return;
    }
    struct Source
    {
        Socket* socket;
        int kind; // 0 discovery, 1 control, 2 video, 3 audio
    };
    std::vector<pollfd> descriptors;
    std::vector<Source> sources;
    auto add = [&](const std::unique_ptr<Socket>& socket, int kind) {
        if (socket && socket->fd >= 0)
        {
            descriptors.push_back(pollfd{socket->fd, POLLIN, 0});
            sources.push_back(Source{socket.get(), kind});
        }
    };
    add(discovery_, 0);
    add(control_, 1);
    if (videoReceiver_)
    {
        descriptors.push_back(pollfd{videoReceiver_->WakeFd(), POLLIN, 0});
        sources.push_back(Source{nullptr, 4});
    }
    else
    {
        add(video_, 2);
    }
    add(audio_, 3);

    const int ready = descriptors.empty()
                          ? 0
                          : ::poll(descriptors.data(), static_cast<nfds_t>(descriptors.size()),
                                   timeoutMs);
    if (ready > 0)
    {
        std::vector<uint8_t> buffer(kDatagramBufferSize);
        for (size_t i = 0; i < descriptors.size(); ++i)
        {
            if (!(descriptors[i].revents & POLLIN))
            {
                continue;
            }
            if (sources[i].kind == 4)
            {
                DrainVideoQueue();
                continue;
            }
            for (int count = 0; count < kMaxDatagramsPerSocketPerPoll; ++count)
            {
                // A handler may have closed this socket (disconnect/reconnect): stop reading it.
                const std::unique_ptr<Socket>* owner = nullptr;
                switch (sources[i].kind)
                {
                case 0: owner = &discovery_; break;
                case 1: owner = &control_; break;
                case 2: owner = &video_; break;
                default: owner = &audio_; break;
                }
                if (!*owner || owner->get() != sources[i].socket)
                {
                    break;
                }
                uint32_t sourceAddress = 0;
                const ssize_t received =
                    sources[i].socket->Receive(buffer.data(), buffer.size(), &sourceAddress);
                if (received == 0 || received == -1)
                {
                    break;
                }
                if (received == -2)
                {
                    continue;
                }
                const size_t size = static_cast<size_t>(received);
                switch (sources[i].kind)
                {
                case 0:
                    HandleDiscoveryDatagram(buffer.data(), size, sourceAddress);
                    break;
                case 1:
                    HandleControlDatagram(buffer.data(), size, sourceAddress);
                    break;
                case 2:
                    HandleVideoDatagram(buffer.data(), size, sourceAddress, Now());
                    break;
                default:
                    HandleAudioDatagram(buffer.data(), size, sourceAddress);
                    break;
                }
            }
        }
    }
    CheckTimers(Now());
}

} // namespace oxr::frame
