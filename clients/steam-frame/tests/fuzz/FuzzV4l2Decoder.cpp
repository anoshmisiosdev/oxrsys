// SPDX-License-Identifier: MPL-2.0
// libFuzzer: each input byte is an operation against V4l2Decoder on the simulated driver
// (submit, pump, release, error injection, resolution change, stall, ioctl failure). The decoder
// must never misuse the driver (FakeV4l2Device::violations); ASan/LSan catch memory and fd misuse.
#include <cerrno>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <vector>

#include "FakeV4l2Device.h"
#include "decode/V4l2Decoder.h"

extern "C" int LLVMFuzzerTestOneInput(const uint8_t* data, size_t size)
{
    using namespace oxr::frame;
    using namespace oxr::frame::test;
    if (size == 0)
    {
        return 0;
    }
    FakeV4l2Config fake;
    fake.captureFormats = (data[0] & 1) ? std::vector<uint32_t>{V4L2_PIX_FMT_NV12M}
                                        : std::vector<uint32_t>{kFourccQc08c, V4L2_PIX_FMT_NV12};
    fake.defaultCaptureFormat = fake.captureFormats.front();
    fake.minBuffersForCapture = (data[0] >> 1) & 7;
    auto owned = std::make_unique<FakeV4l2Device>(fake);
    FakeV4l2Device* device = owned.get();
    std::vector<DecodedFrame> held;
    V4l2Decoder::Callbacks callbacks;
    callbacks.onFrame = [&](const DecodedFrame& frame) { held.push_back(frame); };
    V4l2Decoder decoder(std::move(owned), {}, callbacks);
    if (!decoder.Initialize(nullptr))
    {
        return 0;
    }
    std::vector<uint8_t> payload(4096, 0x5a);
    uint64_t tag = 0;
    for (size_t i = 1; i < size; ++i)
    {
        const uint8_t op = data[i];
        const size_t length = 1 + static_cast<size_t>(op >> 4) * 200;
        switch (op & 15)
        {
        case 0:
            decoder.Submit(payload.data(), length, ++tag, true);
            break;
        case 1:
        case 2:
        case 3:
            decoder.Submit(payload.data(), length, ++tag, false);
            break;
        case 4:
        case 5:
            decoder.Pump(0);
            break;
        case 6:
        case 7:
            if (!held.empty())
            {
                const size_t index = static_cast<size_t>(op >> 4) % held.size();
                decoder.ReleaseFrame(held[index].bufferIndex, held[index].generation);
                held.erase(held.begin() + static_cast<long>(index));
            }
            break;
        case 8:
            device->InjectErrorFrames(1);
            break;
        case 9:
            device->ChangeResolution(320u + 64u * (op >> 4), 240u + 32u * (op >> 4), 320, 240);
            break;
        case 10:
            device->SetStalled(((op >> 4) & 1) != 0);
            break;
        case 11:
            device->FailIoctl(VIDIOC_DQBUF, EIO);
            break;
        case 12:
            decoder.ReleaseFrame(op >> 4, op >> 2); // bogus releases
            break;
        default:
            decoder.Pump(0);
            break;
        }
        if (!device->violations.empty())
        {
            std::abort();
        }
    }
    return 0;
}
