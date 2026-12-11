// SPDX-License-Identifier: MPL-2.0
//
// Shared test helpers: a host-side packetizer that mirrors runtime/src/StreamingServer.cpp's UDP
// video path byte for byte (1400-byte packets, XOR parity after every 10 data packets or at the end
// of a NAL unit), synthetic H.264/H.265 NAL units and deterministic randomness.

#pragma once

#include <oxrsys/protocol/FecCodec.h>
#include <oxrsys/protocol/Protocol.h>

#include <algorithm>
#include <cstdint>
#include <cstring>
#include <random>
#include <vector>

namespace oxr::frame::test
{

using Bytes = std::vector<uint8_t>;

struct Datagram
{
    Bytes bytes;
    bool isParity = false;
    uint16_t packetIndex = 0; // data index or parity group
};

// Splits one NAL unit into datagrams exactly like StreamingServer::SendFrameUdp.
inline std::vector<Datagram> Packetize(const Bytes& nal, uint32_t frameIndex, uint8_t codec,
                                       bool keyframe, int64_t ptsNs, bool withParity = true)
{
    constexpr size_t kPayload = protocol::MAX_PACKET_PAYLOAD;
    const uint32_t total = static_cast<uint32_t>((nal.size() + kPayload - 1) / kPayload);
    std::vector<Datagram> out;
    std::vector<const uint8_t*> payloads(total);
    std::vector<uint16_t> sizes(total);
    size_t offset = 0;
    for (uint32_t i = 0; i < total; ++i)
    {
        const size_t size = std::min(kPayload, nal.size() - offset);
        payloads[i] = nal.data() + offset;
        sizes[i] = static_cast<uint16_t>(size);

        protocol::VideoPacketHeader header{};
        header.frameIndex = frameIndex;
        header.packetIndex = static_cast<uint16_t>(i);
        header.totalPackets = static_cast<uint16_t>(total);
        header.payloadSize = static_cast<uint16_t>(size);
        header.flags = protocol::VIDEO_FLAG_STEREO;
        if (keyframe)
        {
            header.flags |= protocol::VIDEO_FLAG_KEYFRAME;
        }
        if (i == total - 1)
        {
            header.flags |= protocol::VIDEO_FLAG_END_OF_FRAME;
        }
        header.codec = codec;
        header.presentationTimeNs = ptsNs;
        Datagram datagram;
        datagram.packetIndex = static_cast<uint16_t>(i);
        datagram.bytes.resize(sizeof(header) + size);
        std::memcpy(datagram.bytes.data(), &header, sizeof(header));
        std::memcpy(datagram.bytes.data() + sizeof(header), nal.data() + offset, size);
        out.push_back(std::move(datagram));
        offset += size;

        const uint32_t next = i + 1;
        if (withParity && (next % protocol::FEC_GROUP_SIZE == 0 || next == total))
        {
            const uint32_t group = i / protocol::FEC_GROUP_SIZE;
            const uint32_t start = group * protocol::FEC_GROUP_SIZE;
            const uint32_t count = next - start;
            uint8_t parity[kPayload];
            fec::Encode(&payloads[start], &sizes[start], count, parity);
            protocol::VideoPacketHeader fecHeader{};
            fecHeader.frameIndex = frameIndex;
            fecHeader.packetIndex = static_cast<uint16_t>(group);
            fecHeader.totalPackets = static_cast<uint16_t>(total);
            fecHeader.payloadSize = static_cast<uint16_t>(kPayload);
            fecHeader.flags = protocol::VIDEO_FLAG_FEC | protocol::VIDEO_FLAG_STEREO;
            if (keyframe)
            {
                fecHeader.flags |= protocol::VIDEO_FLAG_KEYFRAME;
            }
            fecHeader.fecGroupLastPacketPayloadSize = sizes[start + count - 1];
            fecHeader.codec = codec;
            fecHeader.presentationTimeNs = ptsNs;
            Datagram fecDatagram;
            fecDatagram.isParity = true;
            fecDatagram.packetIndex = static_cast<uint16_t>(group);
            fecDatagram.bytes.resize(sizeof(fecHeader) + kPayload);
            std::memcpy(fecDatagram.bytes.data(), &fecHeader, sizeof(fecHeader));
            std::memcpy(fecDatagram.bytes.data() + sizeof(fecHeader), parity, kPayload);
            out.push_back(std::move(fecDatagram));
        }
    }
    return out;
}

inline Bytes RenderPoseDatagram(uint32_t frameIndex, int64_t ptsNs, const float position[3],
                                const float orientation[4])
{
    protocol::VideoPacketHeader header{};
    header.frameIndex = frameIndex;
    header.totalPackets = 0;
    header.payloadSize = 28;
    header.flags = protocol::VIDEO_FLAG_RENDER_POSE;
    header.presentationTimeNs = ptsNs;
    Bytes bytes(sizeof(header) + 28);
    std::memcpy(bytes.data(), &header, sizeof(header));
    std::memcpy(bytes.data() + sizeof(header), position, 12);
    std::memcpy(bytes.data() + sizeof(header) + 12, orientation, 16);
    return bytes;
}

// Deterministic pseudo-random payload; first bytes avoid accidental start codes.
inline Bytes RandomBytes(std::mt19937& rng, size_t size)
{
    Bytes bytes(size);
    std::uniform_int_distribution<int> byte(1, 255);
    for (auto& b : bytes)
    {
        b = static_cast<uint8_t>(byte(rng));
    }
    return bytes;
}

// ---- Synthetic NAL units (with a 4-byte start code). Payloads never contain 00 00 0x sequences.

inline Bytes Nal(std::initializer_list<uint8_t> header, size_t bodySize, uint8_t fill = 0xAB)
{
    Bytes nal = {0, 0, 0, 1};
    nal.insert(nal.end(), header.begin(), header.end());
    nal.insert(nal.end(), bodySize, fill);
    return nal;
}

// H.265: header byte0 = type << 1, byte1 = 1 (tid). Slice byte2 bit7 = first_slice_segment_in_pic.
inline Bytes HevcVps(size_t body = 20) { return Nal({32 << 1, 1}, body, 0x11); }
inline Bytes HevcSps(size_t body = 40) { return Nal({33 << 1, 1}, body, 0x22); }
inline Bytes HevcPps(size_t body = 8) { return Nal({34 << 1, 1}, body, 0x33); }
inline Bytes HevcSei(size_t body = 12) { return Nal({39 << 1, 1}, body, 0x44); }
inline Bytes HevcIdr(size_t body, bool firstSlice = true)
{
    return Nal({19 << 1, 1, static_cast<uint8_t>(firstSlice ? 0x80 : 0x40)}, body, 0x55);
}
inline Bytes HevcCra(size_t body) { return Nal({21 << 1, 1, 0x80}, body, 0x56); }
inline Bytes HevcTrail(size_t body, bool firstSlice = true)
{
    return Nal({1 << 1, 1, static_cast<uint8_t>(firstSlice ? 0x80 : 0x40)}, body, 0x66);
}

// H.264: header = nal_ref_idc << 5 | type. Slice byte1 bit7 set = first_mb_in_slice == 0.
inline Bytes AvcSps(size_t body = 20) { return Nal({0x67}, body, 0x21); }
inline Bytes AvcPps(size_t body = 6) { return Nal({0x68}, body, 0x31); }
inline Bytes AvcIdr(size_t body, bool firstSlice = true)
{
    return Nal({0x65, static_cast<uint8_t>(firstSlice ? 0x88 : 0x48)}, body, 0x51);
}
inline Bytes AvcNonIdr(size_t body, bool firstSlice = true)
{
    return Nal({0x41, static_cast<uint8_t>(firstSlice ? 0x9a : 0x4a)}, body, 0x61);
}

inline Bytes Concat(std::initializer_list<Bytes> parts)
{
    Bytes all;
    for (const Bytes& part : parts)
    {
        all.insert(all.end(), part.begin(), part.end());
    }
    return all;
}

} // namespace oxr::frame::test
