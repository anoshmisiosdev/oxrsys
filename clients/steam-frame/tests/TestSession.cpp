// SPDX-License-Identifier: MPL-2.0

#include <catch2/catch_test_macros.hpp>

#include <atomic>
#include <thread>

#include "FakeHost.h"

using namespace oxr::frame;
using namespace oxr::frame::test;
namespace protocol = oxr::protocol;

namespace
{
struct Client
{
    std::vector<AccessUnit> units;
    std::vector<ReceivedRenderPose> poses;
    std::vector<std::string> disconnects;
    int connects = 0;
    ParsedAnnounce lastAnnounce;
    std::vector<size_t> audioFrames;

    SessionCallbacks Callbacks()
    {
        SessionCallbacks callbacks;
        callbacks.onConnected = [this](const ParsedAnnounce& a, const std::string&) {
            ++connects;
            lastAnnounce = a;
        };
        callbacks.onDisconnected = [this](const std::string& reason) { disconnects.push_back(reason); };
        callbacks.onAccessUnit = [this](AccessUnit&& unit) { units.push_back(std::move(unit)); };
        callbacks.onRenderPose = [this](const ReceivedRenderPose& pose) { poses.push_back(pose); };
        callbacks.onAudio = [this](const protocol::AudioPacketHeader&, const float*, size_t frames) {
            audioFrames.push_back(frames);
        };
        return callbacks;
    }
};

std::vector<Bytes> KeyframeNals() { return {HevcVps(), HevcSps(), HevcPps(), HevcIdr(5000)}; }
std::vector<Bytes> PFrameNals(size_t size = 1500) { return {HevcTrail(size)}; }

bool Connected(Session& session) { return session.GetState() == Session::State::Streaming; }
} // namespace

TEST_CASE("Session discovers the host by unicast probe and sends a valid ClientConnect", "[session]")
{
    FakeHost host;
    const uint16_t videoPort = FreeUdpPort();
    Client client;
    SessionConfig config = host.MakeClientConfig(videoPort);
    config.connect.deviceName = "Steam Frame";
    config.connect.refreshRateHz = 90;
    Session session(config, client.Callbacks());
    REQUIRE(session.Start(nullptr));
    REQUIRE(PumpUntil(session, host, [&] { return !host.connects.empty(); }));
    CHECK(Connected(session));
    CHECK(client.connects == 1);
    CHECK(client.lastAnnounce.serverName == "Fake OXRSys");
    CHECK(session.GetHost() == "127.0.0.1");
    const auto& connect = host.connects[0];
    CHECK(connect.type == protocol::MessageType::ClientConnect);
    CHECK(connect.versionMinor == 2);
    CHECK(std::string(connect.deviceName) == "Steam Frame");
    CHECK(connect.refreshRateHz == 90);
    CHECK(connect.clientCapabilities == 0);
    CHECK(host.discoveryRequests >= 1);
}

TEST_CASE("Session keeps probing while the host is silent", "[session]")
{
    FakeHost host;
    host.replyToDiscovery = false;
    Client client;
    Session session(host.MakeClientConfig(FreeUdpPort()), client.Callbacks());
    REQUIRE(session.Start(nullptr));
    PumpUntil(session, host, [] { return false; }, 300);
    CHECK(host.discoveryRequests >= 3); // every 50 ms
    CHECK(session.GetState() == Session::State::Discovering);
}

TEST_CASE("Session delivers access units and render poses end to end", "[session][video]")
{
    FakeHost host;
    const uint16_t videoPort = FreeUdpPort();
    Client client;
    Session session(host.MakeClientConfig(videoPort), client.Callbacks());
    REQUIRE(session.Start(nullptr));
    REQUIRE(PumpUntil(session, host, [&] { return Connected(session); }));

    std::vector<Bytes> sentFrames;
    for (uint32_t frame = 0; frame < 60; ++frame)
    {
        const bool key = frame % 30 == 0;
        const auto nals = key ? KeyframeNals() : PFrameNals(1000 + frame * 37);
        sentFrames.push_back(Concat({}));
        for (const auto& nal : nals)
        {
            sentFrames.back().insert(sentFrames.back().end(), nal.begin(), nal.end());
        }
        const float position[3] = {0, 1.6f, 0};
        const float orientation[4] = {0, 0, 0, 1};
        host.SendVideoDatagram(RenderPoseDatagram(frame, frame * 11'000'000LL, position, orientation), videoPort);
        host.SendFrame(nals, frame, 0, key, frame * 11'000'000LL, videoPort);
        session.Poll(1);
    }
    REQUIRE(PumpUntil(session, host, [&] { return client.units.size() >= 60; }));
    REQUIRE(client.units.size() == 60);
    for (size_t i = 0; i < 60; ++i)
    {
        INFO("frame " << i);
        CHECK(client.units[i].data == sentFrames[i]);
        CHECK(client.units[i].frameIndex == i);
        CHECK(client.units[i].keyframe == (i % 30 == 0));
    }
    CHECK(client.poses.size() == 60);
    CHECK(host.keyframeRequests.empty());
}

TEST_CASE("Joining mid-GOP drops P-frames and asks for a keyframe (rate limited)", "[session][video]")
{
    FakeHost host;
    const uint16_t videoPort = FreeUdpPort();
    Client client;
    Session session(host.MakeClientConfig(videoPort), client.Callbacks());
    REQUIRE(session.Start(nullptr));
    REQUIRE(PumpUntil(session, host, [&] { return Connected(session); }));

    const int64_t start = NowNs();
    for (uint32_t frame = 100; frame < 130; ++frame)
    {
        host.SendFrame(PFrameNals(), frame, 0, false, frame, videoPort);
        PumpUntil(session, host, [] { return false; }, 10);
    }
    const double elapsedMs = static_cast<double>(NowNs() - start) / 1e6;
    CHECK(client.units.empty());
    CHECK(session.GetStats().droppedUntilKeyframe == 30);
    REQUIRE_FALSE(host.keyframeRequests.empty());
    CHECK(host.keyframeRequests.size() <= static_cast<size_t>(elapsedMs / 100.0) + 2);
    CHECK((host.keyframeRequests[0].reasonFlags & protocol::KEYFRAME_REASON_FRAME_LOSS) != 0);

    host.SendFrame(KeyframeNals(), 130, 0, true, 130, videoPort);
    host.SendFrame(PFrameNals(), 131, 0, false, 131, videoPort);
    REQUIRE(PumpUntil(session, host, [&] { return client.units.size() >= 2; }));
    CHECK(client.units[0].keyframe);
    CHECK(client.units[1].frameIndex == 131);
}

TEST_CASE("A lost unit gates P-frames until the next keyframe", "[session][video]")
{
    FakeHost host;
    const uint16_t videoPort = FreeUdpPort();
    Client client;
    Session session(host.MakeClientConfig(videoPort), client.Callbacks());
    REQUIRE(session.Start(nullptr));
    REQUIRE(PumpUntil(session, host, [&] { return Connected(session); }));

    host.SendFrame(KeyframeNals(), 0, 0, true, 0, videoPort);
    host.SendFrame(PFrameNals(), 1, 0, false, 1, videoPort);
    // frame 2: big unit with two losses in the first group -> unrecoverable
    host.SendFrame(PFrameNals(20000), 2, 0, false, 2, videoPort,
                   [](const Datagram& d) { return d.isParity || (d.packetIndex != 1 && d.packetIndex != 2); });
    host.SendFrame(PFrameNals(), 3, 0, false, 3, videoPort);
    host.SendFrame(PFrameNals(), 4, 0, false, 4, videoPort);
    host.SendFrame(KeyframeNals(), 5, 0, true, 5, videoPort);
    host.SendFrame(PFrameNals(), 6, 0, false, 6, videoPort);
    REQUIRE(PumpUntil(session, host, [&] { return client.units.size() >= 4; }));
    std::vector<uint32_t> frames;
    for (const auto& u : client.units)
    {
        frames.push_back(u.frameIndex);
    }
    CHECK(frames == std::vector<uint32_t>{0, 1, 5, 6});
    CHECK(session.GetReassemblerStats().unitsDropped == 1);
    CHECK_FALSE(host.keyframeRequests.empty());
}

TEST_CASE("Tracking packets reach the host from another thread with rising timestamps", "[session][tracking]")
{
    FakeHost host;
    Client client;
    Session session(host.MakeClientConfig(FreeUdpPort()), client.Callbacks());
    REQUIRE(session.Start(nullptr));
    REQUIRE(PumpUntil(session, host, [&] { return Connected(session); }));

    std::atomic<bool> run{true};
    std::thread sender([&] {
        TrackingPacketBuilder builder;
        TrackingSample sample;
        int64_t t = 1000;
        while (run)
        {
            sample.timeNs = t;
            t += (t % 3 == 0) ? -5 : 11; // occasionally non-monotonic input
            session.SendTracking(builder.Build(sample));
            std::this_thread::sleep_for(std::chrono::microseconds(500));
        }
    });
    PumpUntil(session, host, [&] {
        std::lock_guard<std::mutex> lock(host.mutex_);
        return host.trackingTimestamps.size() >= 50;
    });
    run = false;
    sender.join();
    host.Service();
    std::lock_guard<std::mutex> lock(host.mutex_);
    REQUIRE(host.trackingTimestamps.size() >= 50);
    for (size_t size : host.trackingSizes)
    {
        CHECK(size == sizeof(protocol::TrackingPacket));
    }
    for (size_t i = 1; i < host.trackingTimestamps.size(); ++i)
    {
        CHECK(host.trackingTimestamps[i] > host.trackingTimestamps[i - 1]);
    }
}

TEST_CASE("Tracking sends race safely with reconnects", "[session][tracking][threads]")
{
    FakeHost host;
    Client client;
    SessionConfig config = host.MakeClientConfig(FreeUdpPort());
    Session session(config, client.Callbacks());
    REQUIRE(session.Start(nullptr));
    std::atomic<bool> run{true};
    std::thread sender([&] {
        TrackingPacketBuilder builder;
        TrackingSample sample;
        while (run)
        {
            sample.timeNs = NowNs();
            session.SendTracking(builder.Build(sample));
            session.RequestKeyframe(protocol::KEYFRAME_REASON_DECODE_STALL, 1);
            // ~display rate x10; a tight loop would starve the session thread on unfair mutexes
            std::this_thread::sleep_for(std::chrono::microseconds(100));
        }
    });
    for (int i = 0; i < 10; ++i)
    {
        PumpUntil(session, host, [&] { return Connected(session); }, 500);
        session.Reconnect("test churn");
        PumpUntil(session, host, [] { return false; }, 20);
    }
    run = false;
    sender.join();
    CHECK(client.connects >= 5);
    CHECK(session.GetStats().disconnects >= 5);
}

TEST_CASE("No video after connecting times out, notifies the host and reconnects", "[session][timeout]")
{
    FakeHost host;
    Client client;
    SessionConfig config = host.MakeClientConfig(FreeUdpPort());
    config.noVideoTimeoutNs = 150'000'000;
    Session session(config, client.Callbacks());
    REQUIRE(session.Start(nullptr));
    REQUIRE(PumpUntil(session, host, [&] { return host.connects.size() >= 2; }, 3000));
    CHECK(host.disconnects >= 1);
    REQUIRE_FALSE(client.disconnects.empty());
    CHECK(client.disconnects[0] == "no video from the host");
}

TEST_CASE("A video stall after streaming started reconnects", "[session][timeout]")
{
    FakeHost host;
    const uint16_t videoPort = FreeUdpPort();
    Client client;
    SessionConfig config = host.MakeClientConfig(videoPort);
    config.videoStallTimeoutNs = 400'000'000; // longer than the 200 ms decode-stall keyframe ask
    Session session(config, client.Callbacks());
    REQUIRE(session.Start(nullptr));
    REQUIRE(PumpUntil(session, host, [&] { return Connected(session); }));
    host.SendFrame(KeyframeNals(), 0, 0, true, 0, videoPort);
    REQUIRE(PumpUntil(session, host, [&] { return client.units.size() == 1; }));
    REQUIRE(PumpUntil(session, host, [&] { return !client.disconnects.empty(); }, 1000));
    CHECK(client.disconnects[0] == "video stalled");
    // a decode-stall keyframe request preceded the reconnect
    bool sawStall = false;
    for (const auto& request : host.keyframeRequests)
    {
        sawStall |= (request.reasonFlags & protocol::KEYFRAME_REASON_DECODE_STALL) != 0;
    }
    CHECK(sawStall);
}

TEST_CASE("Host re-announcing after the grace period means it dropped us", "[session]")
{
    FakeHost host;
    Client client;
    SessionConfig config = host.MakeClientConfig(FreeUdpPort());
    config.reannounceGraceNs = 100'000'000;
    Session session(config, client.Callbacks());
    REQUIRE(session.Start(nullptr));
    REQUIRE(PumpUntil(session, host, [&] { return Connected(session); }));
    host.SendUnsolicitedAnnounce(); // within grace: ignored
    PumpUntil(session, host, [] { return false; }, 30);
    CHECK(client.connects == 1);
    CHECK(session.GetStats().announcesIgnored >= 1);
    PumpUntil(session, host, [] { return false; }, 120);
    host.SendUnsolicitedAnnounce();
    REQUIRE(PumpUntil(session, host, [&] { return client.connects == 2; }));
    CHECK(host.connects.size() == 2);
}

TEST_CASE("A ServerDisconnect from the host ends the session", "[session]")
{
    FakeHost host;
    Client client;
    SessionConfig config = host.MakeClientConfig(FreeUdpPort());
    Session session(config, client.Callbacks());
    REQUIRE(session.Start(nullptr));
    REQUIRE(PumpUntil(session, host, [&] { return Connected(session); }));
    host.replyToDiscovery = false;
    const uint8_t bye = 0x03;
    host.SendControlToClient(&bye, 1);
    REQUIRE(PumpUntil(session, host, [&] { return !client.disconnects.empty(); }));
    CHECK(session.GetState() == Session::State::Discovering);
}

TEST_CASE("Stop notifies the host", "[session]")
{
    FakeHost host;
    Client client;
    Session session(host.MakeClientConfig(FreeUdpPort()), client.Callbacks());
    REQUIRE(session.Start(nullptr));
    REQUIRE(PumpUntil(session, host, [&] { return Connected(session); }));
    session.Stop();
    host.Service();
    CHECK(host.disconnects == 1);
    CHECK(session.GetState() == Session::State::Stopped);
    session.Stop(); // idempotent
    session.Poll(1); // no-op when stopped
}

TEST_CASE("A busy video port keeps the session discovering, then it connects", "[session]")
{
    FakeHost host;
    Client client;
    const uint16_t videoPort = FreeUdpPort();
    const int blocker = OpenLoopbackUdp(videoPort); // no SO_REUSEADDR/PORT
    REQUIRE(blocker >= 0);
    Session session(host.MakeClientConfig(videoPort), client.Callbacks());
    REQUIRE(session.Start(nullptr));
    PumpUntil(session, host, [] { return false; }, 200);
#if defined(__linux__)
    CHECK(session.GetState() == Session::State::Discovering);
    CHECK(host.connects.empty());
#endif
    ::close(blocker);
    REQUIRE(PumpUntil(session, host, [&] { return Connected(session); }));
}

TEST_CASE("Garbage on every socket is survived", "[session][robustness]")
{
    FakeHost host;
    const uint16_t videoPort = FreeUdpPort();
    Client client;
    Session session(host.MakeClientConfig(videoPort), client.Callbacks());
    REQUIRE(session.Start(nullptr));
    REQUIRE(PumpUntil(session, host, [&] { return Connected(session); }));
    std::mt19937 rng(5);
    for (int i = 0; i < 3000; ++i)
    {
        Bytes junk = RandomBytes(rng, rng() % 1600);
        if (!junk.empty() && rng() % 4 == 0)
        {
            junk[0] = 0x01; // fake announces
        }
        host.SendVideoDatagram(junk, videoPort);
        if (!junk.empty())
        {
            host.SendControlToClient(junk.data(), junk.size());
        }
        if (i % 50 == 0)
        {
            session.Poll(0);
        }
    }
    PumpUntil(session, host, [] { return false; }, 100);
    // still alive and able to stream
    host.SendFrame(KeyframeNals(), 999, 0, true, 0, videoPort);
    CHECK(PumpUntil(session, host, [&] {
        for (const auto& u : client.units)
        {
            if (u.frameIndex == 999)
            {
                return true;
            }
        }
        return false;
    }));
}

TEST_CASE("Headset audio datagrams are validated", "[session][audio]")
{
    FakeHost host;
    const uint16_t videoPort = FreeUdpPort();
    const uint16_t audioPort = FreeUdpPort();
    Client client;
    SessionConfig config = host.MakeClientConfig(videoPort, audioPort);
    config.connect.audioOutput = true;
    Session session(config, client.Callbacks());
    REQUIRE(session.Start(nullptr));
    REQUIRE(PumpUntil(session, host, [&] { return Connected(session); }));
    CHECK((host.connects[0].clientCapabilities & protocol::CLIENT_CAPABILITY_UDP_AUDIO) != 0);

    auto audio = [&](uint32_t frames, uint16_t channels, uint16_t format, int sizeDelta, uint32_t rate = 48000) {
        protocol::AudioPacketHeader header{};
        header.frameCount = frames;
        header.channels = channels;
        header.format = format;
        header.sampleRateHz = rate;
        header.payloadSize = frames * channels * 4;
        Bytes bytes(sizeof(header) + header.payloadSize + static_cast<size_t>(std::max(0, sizeDelta)));
        if (sizeDelta < 0)
        {
            bytes.resize(bytes.size() - static_cast<size_t>(-sizeDelta));
        }
        std::memcpy(bytes.data(), &header, sizeof(header));
        host.SendVideoDatagram(bytes, audioPort);
    };
    audio(160, 2, 1, 0);         // valid
    audio(160, 2, 2, 0);         // wrong format
    audio(160, 0, 1, 0);         // no channels
    audio(160, 2, 1, -4);        // truncated
    audio(0, 2, 1, 0);           // empty
    audio(160, 2, 1, 0, 1);      // absurd sample rate
    audio(160, 9, 1, 0);         // too many channels
    audio(160, 2, 1, 12);        // trailing bytes are fine
    PumpUntil(session, host, [&] { return session.GetStats().audioPackets + session.GetStats().audioMalformed >= 8; });
    CHECK(client.audioFrames == std::vector<size_t>{160, 160});
    CHECK(session.GetStats().audioMalformed == 6);
}

#if defined(__linux__)
TEST_CASE("Video from an address other than the host is ignored", "[session][linux]")
{
    FakeHost host;
    FakeHost impostor("127.0.0.2");
    const uint16_t videoPort = FreeUdpPort();
    Client client;
    SessionConfig config = host.MakeClientConfig(videoPort);
    config.bindAddress = "0.0.0.0";
    Session session(config, client.Callbacks());
    REQUIRE(session.Start(nullptr));
    REQUIRE(PumpUntil(session, host, [&] { return Connected(session); }));
    impostor.SendFrame(KeyframeNals(), 1, 0, true, 0, videoPort);
    PumpUntil(session, host, [] { return false; }, 100);
    CHECK(client.units.empty());
    CHECK(session.GetStats().foreignDatagrams > 0);
    host.SendFrame(KeyframeNals(), 2, 0, true, 0, videoPort);
    CHECK(PumpUntil(session, host, [&] { return client.units.size() == 1; }));
}
#endif

TEST_CASE("A silently vanished frame gates until the next keyframe", "[session][video]")
{
    FakeHost host;
    const uint16_t videoPort = FreeUdpPort();
    Client client;
    Session session(host.MakeClientConfig(videoPort), client.Callbacks());
    REQUIRE(session.Start(nullptr));
    REQUIRE(PumpUntil(session, host, [&] { return Connected(session); }));
    host.SendFrame(KeyframeNals(), 0, 0, true, 0, videoPort);
    host.SendFrame(PFrameNals(), 1, 0, false, 1, videoPort);
    // frame 2 never sent at all (data and parity lost): no partial unit, no loss callback
    host.SendFrame(PFrameNals(), 3, 0, false, 3, videoPort);
    host.SendFrame(KeyframeNals(), 4, 0, true, 4, videoPort);
    REQUIRE(PumpUntil(session, host, [&] { return client.units.size() >= 3; }));
    std::vector<uint32_t> frames;
    for (const auto& u : client.units)
    {
        frames.push_back(u.frameIndex);
    }
    CHECK(frames == std::vector<uint32_t>{0, 1, 4});
    CHECK_FALSE(host.keyframeRequests.empty());
}
