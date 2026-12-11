// SPDX-License-Identifier: MPL-2.0
//
// Headset audio playback through PipeWire (SteamOS' audio server). Interleaved float32 PCM from the
// host goes through a small ring buffer: silence on underrun, oldest audio dropped on overflow so
// latency stays bounded.

#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>

namespace oxr::frame
{

class AudioOutput
{
public:
    AudioOutput();
    ~AudioOutput();

    // Queues samples; (re)starts the stream when the format changes. Thread safe.
    void Write(const float* samples, size_t frameCount, uint32_t sampleRate, uint16_t channels);
    void Stop();

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

} // namespace oxr::frame
