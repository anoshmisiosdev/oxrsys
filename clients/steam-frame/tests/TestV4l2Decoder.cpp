// SPDX-License-Identifier: MPL-2.0

#include <catch2/catch_test_macros.hpp>

#include <dirent.h>
#include <fcntl.h>

#include <chrono>
#include <random>
#include <set>

#include "FakeV4l2Device.h"
#include "decode/V4l2Decoder.h"

using namespace oxr::frame;
using namespace oxr::frame::test;

namespace
{
size_t CountOpenFds()
{
    size_t count = 0;
    if (DIR* directory = opendir("/proc/self/fd"))
    {
        while (readdir(directory))
        {
            ++count;
        }
        closedir(directory);
    }
    return count;
}

struct Harness
{
    FakeV4l2Device* device = nullptr;
    std::unique_ptr<V4l2Decoder> decoder;
    std::vector<DecodedFrame> frames;
    std::vector<DecodedFrame> held;
    std::vector<std::string> keyframeReasons;
    std::vector<uint64_t> retired;
    bool releaseImmediately = true;

    explicit Harness(FakeV4l2Config fake = {}, V4l2Decoder::Config config = {})
    {
        auto owned = std::make_unique<FakeV4l2Device>(std::move(fake));
        device = owned.get();
        V4l2Decoder::Callbacks callbacks;
        callbacks.onFrame = [this](const DecodedFrame& frame) {
            frames.push_back(frame);
            if (releaseImmediately)
            {
                decoder->ReleaseFrame(frame.bufferIndex, frame.generation);
            }
            else
            {
                held.push_back(frame);
            }
        };
        callbacks.onKeyframeNeeded = [this](const char* reason) { keyframeReasons.emplace_back(reason); };
        callbacks.onGenerationRetired = [this](uint64_t generation) { retired.push_back(generation); };
        decoder = std::make_unique<V4l2Decoder>(std::move(owned), config, callbacks);
    }

    bool Init()
    {
        std::string error;
        const bool ok = decoder->Initialize(&error);
        INFO(error);
        return ok;
    }

    V4l2Decoder::SubmitResult Submit(uint64_t tag, bool key, size_t size = 1000)
    {
        std::vector<uint8_t> data(size, 0x42);
        return decoder->Submit(data.data(), data.size(), tag, key);
    }

    void Pump(int times = 4)
    {
        for (int i = 0; i < times; ++i)
        {
            decoder->Pump(0);
        }
    }

    void ReleaseHeld()
    {
        for (const auto& frame : held)
        {
            decoder->ReleaseFrame(frame.bufferIndex, frame.generation);
        }
        held.clear();
    }
};
} // namespace

TEST_CASE("Decodes on an iris-like device with NV12 output and tag round trip", "[v4l2]")
{
    Harness h;
    REQUIRE(h.Init());
    CHECK(h.decoder->GetState() == V4l2Decoder::State::WaitingForKeyframe);
    CHECK(h.decoder->GetDriverName() == "iris_driver");

    CHECK(h.Submit(1, false) == V4l2Decoder::SubmitResult::DroppedNotKeyframe);
    CHECK(h.Submit(2, false) == V4l2Decoder::SubmitResult::DroppedNotKeyframe);
    CHECK(h.keyframeReasons.size() == 1); // asked once per gap

    CHECK(h.Submit(123456789123ull, true) == V4l2Decoder::SubmitResult::Queued);
    CHECK(h.decoder->GetState() == V4l2Decoder::State::WaitingForFormat);
    h.Pump();
    CHECK(h.decoder->GetState() == V4l2Decoder::State::Decoding);
    REQUIRE(h.frames.size() == 1);
    const DecodedFrame& f = h.frames[0];
    CHECK(f.tag == 123456789123ull);
    CHECK(f.pixelFormat == V4L2_PIX_FMT_NV12); // switched away from the compressed default
    CHECK(f.allocWidth == 1920);
    CHECK(f.allocHeight == 1088);
    CHECK(f.visibleWidth == 1920);
    CHECK(f.visibleHeight == 1080);
    CHECK(f.luma.pitch == 1920);
    CHECK(f.luma.dmabufFd >= 0);
    CHECK(f.chroma.dmabufFd == f.luma.dmabufFd);
    CHECK(f.chroma.offset == 1920u * 1088u);
    CHECK(f.generation == 1);

    for (uint64_t tag = 10; tag < 40; ++tag)
    {
        REQUIRE(h.Submit(tag, false) == V4l2Decoder::SubmitResult::Queued);
        h.Pump(1);
    }
    h.Pump();
    REQUIRE(h.frames.size() == 31);
    for (size_t i = 1; i < h.frames.size(); ++i)
    {
        CHECK(h.frames[i].tag == 9 + i);
    }
    CHECK(h.device->violations.empty());
}

TEST_CASE("Initialization rejects unusable devices", "[v4l2]")
{
    SECTION("not a multi-planar M2M device")
    {
        FakeV4l2Config fake;
        fake.deviceCaps = V4L2_CAP_VIDEO_CAPTURE | V4L2_CAP_STREAMING;
        Harness h(fake);
        CHECK_FALSE(h.Init());
        CHECK(h.decoder->GetState() == V4l2Decoder::State::Failed);
    }
    SECTION("unknown driver unless any driver is allowed")
    {
        FakeV4l2Config fake;
        fake.driver = "uvcvideo";
        Harness strict(fake);
        CHECK_FALSE(strict.Init());
        V4l2Decoder::Config any;
        any.preferredDrivers.clear();
        Harness lenient(fake, any);
        CHECK(lenient.Init());
    }
    SECTION("codec not offered")
    {
        FakeV4l2Config fake;
        fake.outputFormats = {V4L2_PIX_FMT_H264};
        Harness h(fake); // decoder defaults to H.265
        CHECK_FALSE(h.Init());
    }
    SECTION("ioctl failures during setup")
    {
        for (unsigned long request : {VIDIOC_QUERYCAP, VIDIOC_S_FMT, VIDIOC_SUBSCRIBE_EVENT,
                                      VIDIOC_REQBUFS, VIDIOC_QUERYBUF, VIDIOC_STREAMON})
        {
            Harness h;
            h.device->FailIoctl(request, EIO);
            CHECK_FALSE(h.Init());
            CHECK(h.device->violations.empty());
        }
    }
    SECTION("invalid configuration")
    {
        V4l2Decoder::Config config;
        config.outputBufferCount = 0;
        Harness h({}, config);
        CHECK_FALSE(h.Init());
    }
    SECTION("double initialization")
    {
        Harness h;
        REQUIRE(h.Init());
        CHECK_FALSE(h.Init());
    }
}

TEST_CASE("A decoder offering only compressed output fails instead of showing garbage", "[v4l2]")
{
    FakeV4l2Config fake;
    fake.captureFormats = {kFourccQc08c};
    Harness h(fake);
    REQUIRE(h.Init());
    REQUIRE(h.Submit(1, true) == V4l2Decoder::SubmitResult::Queued);
    h.Pump();
    CHECK(h.decoder->GetState() == V4l2Decoder::State::Failed);
    CHECK(h.decoder->Pump(0) < 0);
    CHECK(h.Submit(2, true) == V4l2Decoder::SubmitResult::Failed);
    CHECK(h.frames.empty());
}

TEST_CASE("Two-plane NV12M output exposes separate luma/chroma buffers", "[v4l2]")
{
    FakeV4l2Config fake;
    fake.captureFormats = {V4L2_PIX_FMT_NV12M};
    fake.defaultCaptureFormat = V4L2_PIX_FMT_NV12M;
    Harness h(fake);
    REQUIRE(h.Init());
    h.Submit(5, true);
    h.Pump();
    REQUIRE(h.frames.size() == 1);
    CHECK(h.frames[0].pixelFormat == V4L2_PIX_FMT_NV12M);
    CHECK(h.frames[0].chroma.dmabufFd != h.frames[0].luma.dmabufFd);
    CHECK(h.frames[0].chroma.offset == 0);
    CHECK(h.device->violations.empty());
}

TEST_CASE("Visible rectangle falls back when selection is unavailable", "[v4l2]")
{
    SECTION("no selection support")
    {
        FakeV4l2Config fake;
        fake.supportsSelection = false;
        Harness h(fake);
        REQUIRE(h.Init());
        h.Submit(1, true);
        h.Pump();
        REQUIRE(h.frames.size() == 1);
        CHECK(h.frames[0].visibleHeight == 1088);
    }
    SECTION("only the multi-planar buffer type is accepted")
    {
        FakeV4l2Config fake;
        fake.selectionOnlyMplaneType = true;
        Harness h(fake);
        REQUIRE(h.Init());
        h.Submit(1, true);
        h.Pump();
        REQUIRE(h.frames.size() == 1);
        CHECK(h.frames[0].visibleHeight == 1080);
    }
}

TEST_CASE("Missing MIN_BUFFERS control uses a sane default", "[v4l2]")
{
    FakeV4l2Config fake;
    fake.minBuffersForCapture = 0;
    Harness h(fake);
    REQUIRE(h.Init());
    h.Submit(1, true);
    h.Pump();
    CHECK(h.decoder->GetCaptureBufferCount() == 4 + 4);
}

TEST_CASE("Frames held by the renderer are not requeued until released", "[v4l2]")
{
    Harness h;
    h.releaseImmediately = false;
    REQUIRE(h.Init());
    h.Submit(0, true);
    for (uint64_t tag = 1; tag < 40; ++tag)
    {
        h.Submit(tag, false);
        h.Pump(1);
    }
    h.Pump();
    const uint32_t capacity = h.decoder->GetCaptureBufferCount();
    CHECK(h.frames.size() == capacity); // every buffer is held; decoding waits
    CHECK(h.device->captureQueued() == 0);
    CHECK(h.decoder->GetCaptureBuffersHeldByClient() == capacity);

    const DecodedFrame first = h.held.front();
    h.held.erase(h.held.begin());
    h.decoder->ReleaseFrame(first.bufferIndex, first.generation);
    h.decoder->ReleaseFrame(first.bufferIndex, first.generation); // double release: ignored
    h.decoder->ReleaseFrame(first.bufferIndex, first.generation + 7); // unknown generation
    h.decoder->ReleaseFrame(999, first.generation);                   // unknown index
    h.Pump();
    CHECK(h.frames.size() == capacity + 1);
    CHECK(h.device->violations.empty());
}

TEST_CASE("Resolution change drains, reallocates and retires buffers once released", "[v4l2]")
{
    Harness h;
    h.releaseImmediately = false;
    REQUIRE(h.Init());
    h.Submit(0, true);
    h.Submit(1, false);
    h.Pump();
    REQUIRE(h.held.size() == 2);
    const size_t fdsBefore = h.device->OpenExportedFds();

    h.device->ChangeResolution(1280, 720, 1280, 720);
    h.Submit(2, true);
    h.Pump(6);
    CHECK(h.decoder->GetGeneration() == 2);
    CHECK(h.decoder->GetStats().resolutionChanges == 1);
    CHECK(h.retired.empty()); // two gen-1 buffers still held by the renderer
    REQUIRE(h.frames.size() >= 3);
    const DecodedFrame& latest = h.frames.back();
    CHECK(latest.generation == 2);
    CHECK(latest.allocWidth == 1280);
    CHECK(latest.allocHeight == 720);
    CHECK(latest.tag == 2);

    // Held gen-1 fds stay valid until released.
    for (const auto& frame : h.held)
    {
        if (frame.generation == 1)
        {
            CHECK(fcntl(frame.luma.dmabufFd, F_GETFD) != -1);
        }
    }
    h.ReleaseHeld();
    CHECK(h.retired == std::vector<uint64_t>{1});
    CHECK(h.device->OpenExportedFds() <= fdsBefore);
    CHECK(h.device->violations.empty());
}

TEST_CASE("Resolution change with nothing held retires the old generation immediately", "[v4l2]")
{
    Harness h;
    REQUIRE(h.Init());
    h.Submit(0, true);
    h.Pump();
    h.device->ChangeResolution(3840, 2160, 3840, 2160);
    h.Pump(6);
    CHECK(h.retired == std::vector<uint64_t>{1});
    CHECK(h.decoder->GetGeneration() == 2);
    CHECK(h.device->violations.empty());
}

TEST_CASE("Error frames request a keyframe and gate P-frames", "[v4l2]")
{
    Harness h;
    REQUIRE(h.Init());
    h.Submit(0, true);
    h.Pump();
    h.device->InjectErrorFrames(1);
    h.Submit(1, false);
    h.Pump();
    CHECK(h.frames.size() == 1); // the errored frame is not shown
    CHECK(h.decoder->GetStats().errorFrames == 1);
    REQUIRE_FALSE(h.keyframeReasons.empty());
    CHECK(h.keyframeReasons.back() == std::string("hardware decode error"));
    CHECK(h.Submit(2, false) == V4l2Decoder::SubmitResult::DroppedNotKeyframe);
    CHECK(h.Submit(3, true) == V4l2Decoder::SubmitResult::Queued);
    h.Pump();
    CHECK(h.frames.back().tag == 3);
    // the errored buffer went back to the driver
    CHECK(h.device->captureQueued() == h.decoder->GetCaptureBufferCount());
}

TEST_CASE("A stalled decoder exhausts bitstream buffers and recovers", "[v4l2]")
{
    Harness h;
    REQUIRE(h.Init());
    h.Submit(0, true);
    h.Pump();
    h.device->SetStalled(true);
    const uint32_t free = h.decoder->GetFreeOutputBuffers();
    for (uint32_t i = 0; i < free; ++i)
    {
        CHECK(h.Submit(100 + i, false) == V4l2Decoder::SubmitResult::Queued);
    }
    CHECK(h.Submit(999, false) == V4l2Decoder::SubmitResult::DroppedNoBuffer);
    CHECK(h.decoder->GetStats().droppedNoBuffer == 1);
    h.device->SetStalled(false);
    h.Pump();
    CHECK(h.Submit(1000, false) == V4l2Decoder::SubmitResult::DroppedNotKeyframe);
    CHECK(h.Submit(1001, true) == V4l2Decoder::SubmitResult::Queued);
    h.Pump();
    CHECK(h.frames.back().tag == 1001);
    CHECK(h.device->violations.empty());
}

TEST_CASE("Oversized and empty access units are rejected", "[v4l2]")
{
    V4l2Decoder::Config config;
    config.bitstreamBufferSize = 4096;
    FakeV4l2Config fake;
    fake.outputBufferSize = 4096;
    Harness h(fake, config);
    REQUIRE(h.Init());
    CHECK(h.Submit(1, true, 5000) == V4l2Decoder::SubmitResult::DroppedTooLarge);
    CHECK(h.decoder->Submit(nullptr, 0, 2, true) == V4l2Decoder::SubmitResult::DroppedEmpty);
    CHECK(h.Submit(3, true, 4096) == V4l2Decoder::SubmitResult::Queued);
    CHECK(h.device->violations.empty());
}

TEST_CASE("A driver returning a bogus buffer index fails cleanly", "[v4l2][robustness]")
{
    Harness h;
    REQUIRE(h.Init());
    h.Submit(0, true);
    h.Pump();
    h.device->CorruptNextCaptureIndex(99);
    h.Pump();
    CHECK(h.decoder->GetState() == V4l2Decoder::State::Failed);
    CHECK(h.decoder->Pump(0) < 0);
}

TEST_CASE("DMA-BUF export failure fails cleanly", "[v4l2][robustness]")
{
    Harness h;
    REQUIRE(h.Init());
    h.device->FailIoctl(VIDIOC_EXPBUF, ENOTTY);
    h.Submit(0, true);
    h.Pump();
    CHECK(h.decoder->GetState() == V4l2Decoder::State::Failed);
}

TEST_CASE("Other mid-stream ioctl failures fail cleanly", "[v4l2][robustness]")
{
    for (unsigned long request : {VIDIOC_G_FMT, VIDIOC_DQEVENT, VIDIOC_QBUF})
    {
        Harness h;
        REQUIRE(h.Init());
        h.device->FailIoctl(request, EIO, -1);
        h.Submit(0, true);
        h.Pump();
        CHECK(h.decoder->GetState() == V4l2Decoder::State::Failed);
    }
}

TEST_CASE("POLLERR before CAPTURE streams does not busy-spin", "[v4l2]")
{
    Harness h;
    REQUIRE(h.Init());
    const auto start = std::chrono::steady_clock::now();
    for (int i = 0; i < 20; ++i)
    {
        h.decoder->Pump(10);
    }
    const auto elapsed = std::chrono::steady_clock::now() - start;
    CHECK(elapsed >= std::chrono::milliseconds(30));
    CHECK(h.device->pollCalls == 20);
}

TEST_CASE("Nothing leaks across the decoder's lifetime", "[v4l2]")
{
    const size_t before = CountOpenFds();
    {
        Harness h;
        h.releaseImmediately = false;
        REQUIRE(h.Init());
        h.Submit(0, true);
        h.Submit(1, false);
        h.Pump();
        h.device->ChangeResolution(1280, 720, 1280, 720);
        h.Submit(2, true);
        h.Pump(6);
        // destroyed while still holding frames of both generations
        CHECK_FALSE(h.held.empty());
        h.decoder.reset(); // closes held and retired DMA-BUFs too
    }
    CHECK(CountOpenFds() == before);
}

TEST_CASE("CreateV4l2Decoder probes candidates in order", "[v4l2]")
{
    int opened = 0;
    auto opener = [&](const std::string& path) -> std::unique_ptr<V4l2Device> {
        ++opened;
        if (path == "/dev/missing")
        {
            return nullptr;
        }
        FakeV4l2Config fake;
        if (path == "/dev/camera")
        {
            fake.driver = "uvcvideo";
            fake.deviceCaps = V4L2_CAP_VIDEO_CAPTURE | V4L2_CAP_STREAMING;
        }
        if (path == "/dev/encoder")
        {
            fake.outputFormats = {V4L2_PIX_FMT_NV12}; // an encoder takes raw frames
        }
        return std::make_unique<FakeV4l2Device>(fake, path);
    };
    std::string error;
    auto decoder = CreateV4l2Decoder({}, {}, {"/dev/missing", "/dev/camera", "/dev/encoder", "/dev/video-dec0"},
                                     opener, &error);
    REQUIRE(decoder);
    CHECK(opened == 4);

    auto none = CreateV4l2Decoder({}, {}, {"/dev/camera", "/dev/encoder"}, opener, &error);
    CHECK_FALSE(none);
    CHECK(error.find("/dev/camera") != std::string::npos);
    CHECK(error.find("/dev/encoder") != std::string::npos);

    auto empty = CreateV4l2Decoder({}, {}, {}, opener, &error);
    CHECK_FALSE(empty);
    CHECK(error == "no V4L2 device nodes found");
}

TEST_CASE("Tags survive the trip through a V4L2 timestamp", "[v4l2]")
{
    for (uint64_t tag : {0ull, 1ull, 999999ull, 1000000ull, 1796979173620967ull, (1ull << 52) + 12345})
    {
        long seconds = 0;
        long microseconds = 0;
        V4l2Decoder::TagToTimeval(tag, &seconds, &microseconds);
        CHECK(microseconds < 1000000);
        CHECK(V4l2Decoder::TimevalToTag(seconds, microseconds) == tag);
    }
    CHECK(V4l2Decoder::TimevalToTag(-1, 5) == 0);
}

TEST_CASE("Random operation sequences keep the decoder and driver consistent", "[v4l2][property]")
{
    for (unsigned seed = 1; seed <= 25; ++seed)
    {
        std::mt19937 rng(seed);
        const size_t fdsBefore = CountOpenFds();
        {
            Harness h;
            h.releaseImmediately = false;
            REQUIRE(h.Init());
            uint64_t tag = 0;
            for (int step = 0; step < 400; ++step)
            {
                switch (rng() % 10)
                {
                case 0:
                    h.Submit(++tag, true, 1 + rng() % 3000);
                    break;
                case 1:
                case 2:
                case 3:
                    h.Submit(++tag, false, 1 + rng() % 3000);
                    break;
                case 4:
                case 5:
                    h.decoder->Pump(0);
                    break;
                case 6:
                    if (!h.held.empty())
                    {
                        const size_t i = rng() % h.held.size();
                        h.decoder->ReleaseFrame(h.held[i].bufferIndex, h.held[i].generation);
                        h.held.erase(h.held.begin() + static_cast<long>(i));
                    }
                    break;
                case 7:
                    h.device->InjectErrorFrames(static_cast<int>(rng() % 2));
                    break;
                case 8:
                    if (rng() % 8 == 0)
                    {
                        const uint32_t w = 640 + 64 * (rng() % 20);
                        const uint32_t hh = 360 + 32 * (rng() % 20);
                        h.device->ChangeResolution(w, hh, w, hh);
                    }
                    break;
                default:
                    h.device->SetStalled(rng() % 4 == 0);
                    break;
                }
                INFO("seed " << seed << " step " << step);
                REQUIRE(h.device->violations.empty());
                REQUIRE(h.decoder->GetState() != V4l2Decoder::State::Failed);
            }
            // tags of delivered frames are strictly increasing within a generation
            for (size_t i = 1; i < h.frames.size(); ++i)
            {
                if (h.frames[i].generation == h.frames[i - 1].generation)
                {
                    CHECK(h.frames[i].tag > h.frames[i - 1].tag);
                }
            }
        }
        CHECK(CountOpenFds() == fdsBefore);
    }
}
