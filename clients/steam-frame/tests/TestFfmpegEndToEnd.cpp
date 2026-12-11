// SPDX-License-Identifier: MPL-2.0
//
// Real encoder output through the client's receive path, decoded by libavcodec.
// CI generates the streams with ffmpeg (x264/x265, no B-frames, parameter sets repeated on every
// keyframe - like the OXRSys host) into $OXRF_TEST_STREAMS/{stream.264,stream.265}.

#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>

extern "C" {
#include <libavcodec/avcodec.h>
}

#include <cstdlib>
#include <fstream>
#include <iterator>
#include <string>

#include "TestHelpers.h"
#include "core/Bitstream.h"
#include "core/VideoReassembler.h"

using namespace oxr::frame;
using namespace oxr::frame::test;

namespace
{
std::string StreamPath(const char* name)
{
    const char* dir = std::getenv("OXRF_TEST_STREAMS");
    return dir ? std::string(dir) + "/" + name : std::string();
}

Bytes ReadFile(const std::string& path)
{
    std::ifstream file(path, std::ios::binary);
    return Bytes(std::istreambuf_iterator<char>(file), std::istreambuf_iterator<char>());
}

// Splits an elementary stream into access units of NAL payloads (no start codes).
std::vector<std::vector<Bytes>> SplitAccessUnits(const Bytes& stream, StreamCodec codec)
{
    std::vector<std::vector<Bytes>> units;
    std::vector<Bytes> current;
    bool currentHasVcl = false;
    for (const NalInfo& nal : SplitAnnexB(stream.data(), stream.size(), codec))
    {
        const bool prefix = nal.isParameterSet || (codec == StreamCodec::H265 ? (nal.type == 35 || nal.type == 39)
                                                                               : (nal.type == 9 || nal.type == 6));
        const bool startsPicture = nal.isVcl && nal.firstSliceOfPicture;
        if (currentHasVcl && (prefix || startsPicture))
        {
            units.push_back(std::move(current));
            current.clear();
            currentHasVcl = false;
        }
        current.emplace_back(stream.begin() + static_cast<long>(nal.offset),
                             stream.begin() + static_cast<long>(nal.offset + nal.size));
        currentHasVcl |= nal.isVcl;
    }
    if (!current.empty())
    {
        units.push_back(std::move(current));
    }
    return units;
}

struct Decoder
{
    const AVCodec* codec = nullptr;
    AVCodecContext* context = nullptr;
    AVPacket* packet = nullptr;
    AVFrame* frame = nullptr;
    int decoded = 0;
    int errors = 0;

    explicit Decoder(StreamCodec streamCodec)
    {
        codec = avcodec_find_decoder(streamCodec == StreamCodec::H264 ? AV_CODEC_ID_H264 : AV_CODEC_ID_HEVC);
        REQUIRE(codec);
        context = avcodec_alloc_context3(codec);
        context->err_recognition = AV_EF_EXPLODE | AV_EF_CRCCHECK | AV_EF_BITSTREAM;
        context->thread_count = 1; // deterministic, and no frame-threading delay
        REQUIRE(avcodec_open2(context, codec, nullptr) == 0);
        packet = av_packet_alloc();
        frame = av_frame_alloc();
    }
    ~Decoder()
    {
        av_frame_free(&frame);
        av_packet_free(&packet);
        avcodec_free_context(&context);
    }

    void Decode(const Bytes& accessUnit)
    {
        REQUIRE(av_new_packet(packet, static_cast<int>(accessUnit.size())) == 0);
        std::memcpy(packet->data, accessUnit.data(), accessUnit.size());
        if (avcodec_send_packet(context, packet) < 0)
        {
            ++errors;
        }
        av_packet_unref(packet);
        Drain();
    }

    void Drain()
    {
        while (avcodec_receive_frame(context, frame) == 0)
        {
            ++decoded;
            if (frame->decode_error_flags != 0 || (frame->flags & AV_FRAME_FLAG_CORRUPT))
            {
                ++errors;
            }
            av_frame_unref(frame);
        }
    }

    void Flush()
    {
        avcodec_send_packet(context, nullptr);
        Drain();
    }
};

struct Received
{
    std::vector<AccessUnit> units;
    AccessUnitAssembler assembler{[this](AccessUnit&& unit) { units.push_back(std::move(unit)); }};
    VideoReassembler reassembler{
        [this](const ReassembledNal& nal) {
            assembler.Push(nal.data, nal.size, nal.frameIndex, nal.presentationTimeNs, nal.receiveTimeNs,
                           nal.codec == 1 ? StreamCodec::H264 : StreamCodec::H265,
                           (nal.flags & oxr::protocol::VIDEO_FLAG_KEYFRAME) != 0);
        },
        [](const ReceivedRenderPose&) {}, [](uint32_t, uint32_t, uint32_t) {}};
};
} // namespace

TEST_CASE("Real encoder output survives the receive path byte for byte and decodes", "[ffmpeg][e2e]")
{
    const bool hevc = GENERATE(false, true);
    const StreamCodec codec = hevc ? StreamCodec::H265 : StreamCodec::H264;
    const std::string path = StreamPath(hevc ? "stream.265" : "stream.264");
    if (path.empty())
    {
        SKIP("OXRF_TEST_STREAMS not set");
    }
    const Bytes stream = ReadFile(path);
    REQUIRE_FALSE(stream.empty());
    const auto accessUnits = SplitAccessUnits(stream, codec);
    REQUIRE(accessUnits.size() >= 100); // CI generates 120 frames with a keyframe every 45

    Received received;
    std::vector<Bytes> expected;
    for (size_t index = 0; index < accessUnits.size(); ++index)
    {
        Bytes joined;
        for (const Bytes& nal : accessUnits[index])
        {
            const Bytes withStartCode = Concat({Bytes{0, 0, 0, 1}, nal});
            joined.insert(joined.end(), withStartCode.begin(), withStartCode.end());
            for (const Datagram& d : Packetize(withStartCode, static_cast<uint32_t>(index), hevc ? 0 : 1,
                                               false, static_cast<int64_t>(index)))
            {
                received.reassembler.OnDatagram(d.bytes.data(), d.bytes.size(), 0);
            }
        }
        expected.push_back(joined);
    }
    REQUIRE(received.units.size() == accessUnits.size());
    Decoder decoder(codec);
    int keyframes = 0;
    for (size_t i = 0; i < received.units.size(); ++i)
    {
        INFO("access unit " << i);
        const bool same = received.units[i].data == expected[i];
        CHECK(same);
        keyframes += received.units[i].keyframe ? 1 : 0;
        decoder.Decode(received.units[i].data);
    }
    decoder.Flush();
    CHECK(received.units.front().keyframe);
    CHECK(keyframes >= 3);
    CHECK(decoder.errors == 0);
    CHECK(decoder.decoded == static_cast<int>(accessUnits.size()));
}

TEST_CASE("Under packet loss, gated output always decodes without errors", "[ffmpeg][e2e][property]")
{
    const bool hevc = GENERATE(false, true);
    const int lossPercent = GENERATE(2, 6);
    const StreamCodec codec = hevc ? StreamCodec::H265 : StreamCodec::H264;
    const std::string path = StreamPath(hevc ? "stream.265" : "stream.264");
    if (path.empty())
    {
        SKIP("OXRF_TEST_STREAMS not set");
    }
    const auto accessUnits = SplitAccessUnits(ReadFile(path), codec);
    std::mt19937 rng(static_cast<unsigned>(lossPercent + (hevc ? 100 : 0)));

    Received received;
    for (size_t index = 0; index < accessUnits.size(); ++index)
    {
        for (const Bytes& nal : accessUnits[index])
        {
            for (const Datagram& d : Packetize(Concat({Bytes{0, 0, 0, 1}, nal}), static_cast<uint32_t>(index),
                                               hevc ? 0 : 1, false, static_cast<int64_t>(index)))
            {
                if (static_cast<int>(rng() % 100) >= lossPercent)
                {
                    received.reassembler.OnDatagram(d.bytes.data(), d.bytes.size(), 0);
                }
            }
        }
    }
    received.reassembler.Flush(0);

    // The session's gate: after a gap or a keyframe missing parameter sets, wait for a keyframe.
    Decoder decoder(codec);
    bool needKeyframe = true;
    bool haveLast = false;
    uint32_t last = 0;
    int passed = 0;
    for (const AccessUnit& unit : received.units)
    {
        if (!unit.keyframe && haveLast && unit.frameIndex != last + 1)
        {
            needKeyframe = true;
        }
        if (unit.irapMissingParameterSets)
        {
            needKeyframe = true;
        }
        if (needKeyframe && !unit.keyframe)
        {
            continue;
        }
        needKeyframe = false;
        haveLast = true;
        last = unit.frameIndex;
        decoder.Decode(unit.data);
        ++passed;
    }
    decoder.Flush();
    INFO("loss " << lossPercent << "% passed " << passed << " of " << accessUnits.size());
    CHECK(passed > 0);
    CHECK(decoder.errors == 0);
}
