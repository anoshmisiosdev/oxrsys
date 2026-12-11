// SPDX-License-Identifier: MPL-2.0

#include "AudioOutput.h"

#include <algorithm>
#include <cstring>
#include <deque>
#include <mutex>
#include <vector>

#include "core/Log.h"

#if defined(OXRF_HAVE_PIPEWIRE)
#include <pipewire/pipewire.h>
#include <spa/param/audio/format-utils.h>
#endif

namespace oxr::frame
{

#if defined(OXRF_HAVE_PIPEWIRE)

struct AudioOutput::Impl
{
    std::mutex mutex;
    std::vector<float> ring;
    size_t readPos = 0;
    size_t fill = 0; // samples (not frames)
    uint32_t rate = 0;
    uint16_t channels = 0;
    bool initialized = false;

    pw_thread_loop* loop = nullptr;
    pw_stream* stream = nullptr;
    spa_hook listener{};
    pw_stream_events events{};

    static void OnProcess(void* data)
    {
        auto* self = static_cast<Impl*>(data);
        pw_buffer* buffer = pw_stream_dequeue_buffer(self->stream);
        if (!buffer)
        {
            return;
        }
        spa_buffer* spa = buffer->buffer;
        auto* out = static_cast<float*>(spa->datas[0].data);
        if (!out)
        {
            pw_stream_queue_buffer(self->stream, buffer);
            return;
        }
        const uint32_t stride = sizeof(float) * std::max<uint16_t>(1, self->channels);
        uint32_t frames = spa->datas[0].maxsize / stride;
        if (buffer->requested > 0)
        {
            frames = std::min<uint32_t>(frames, static_cast<uint32_t>(buffer->requested));
        }
        const size_t wanted = static_cast<size_t>(frames) * self->channels;
        {
            std::lock_guard<std::mutex> lock(self->mutex);
            const size_t available = std::min(wanted, self->fill);
            for (size_t i = 0; i < available; ++i)
            {
                out[i] = self->ring[(self->readPos + i) % self->ring.size()];
            }
            self->readPos = (self->readPos + available) % self->ring.size();
            self->fill -= available;
            std::fill(out + available, out + wanted, 0.0f); // underrun: silence
        }
        spa->datas[0].chunk->offset = 0;
        spa->datas[0].chunk->stride = static_cast<int32_t>(stride);
        spa->datas[0].chunk->size = frames * stride;
        pw_stream_queue_buffer(self->stream, buffer);
    }

    void CloseStream()
    {
        if (loop)
        {
            pw_thread_loop_lock(loop);
            if (stream)
            {
                pw_stream_destroy(stream);
                stream = nullptr;
            }
            pw_thread_loop_unlock(loop);
        }
    }

    bool OpenStream(uint32_t newRate, uint16_t newChannels)
    {
        if (!initialized)
        {
            pw_init(nullptr, nullptr);
            initialized = true;
            loop = pw_thread_loop_new("oxrsys-audio", nullptr);
            if (!loop || pw_thread_loop_start(loop) != 0)
            {
                OXRF_LOGE("PipeWire: cannot start the audio thread");
                return false;
            }
        }
        CloseStream();
        {
            std::lock_guard<std::mutex> lock(mutex);
            rate = newRate;
            channels = newChannels;
            ring.assign(static_cast<size_t>(newRate) * newChannels / 4, 0.0f); // 250 ms
            readPos = 0;
            fill = 0;
        }
        pw_thread_loop_lock(loop);
        events = pw_stream_events{};
        events.version = PW_VERSION_STREAM_EVENTS;
        events.process = OnProcess;
        pw_properties* props = pw_properties_new(PW_KEY_MEDIA_TYPE, "Audio", PW_KEY_MEDIA_CATEGORY,
                                                 "Playback", PW_KEY_MEDIA_ROLE, "Game",
                                                 PW_KEY_NODE_LATENCY, "256/48000", nullptr);
        stream = pw_stream_new_simple(pw_thread_loop_get_loop(loop), "OXRSys headset audio", props,
                                      &events, this);
        uint8_t podBuffer[1024];
        spa_pod_builder builder = SPA_POD_BUILDER_INIT(podBuffer, sizeof(podBuffer));
        spa_audio_info_raw info{};
        info.format = SPA_AUDIO_FORMAT_F32;
        info.rate = newRate;
        info.channels = newChannels;
        const spa_pod* params[1] = {spa_format_audio_raw_build(&builder, SPA_PARAM_EnumFormat, &info)};
        const int result = stream ? pw_stream_connect(stream, PW_DIRECTION_OUTPUT, PW_ID_ANY,
                                                      static_cast<pw_stream_flags>(PW_STREAM_FLAG_AUTOCONNECT |
                                                                                   PW_STREAM_FLAG_MAP_BUFFERS |
                                                                                   PW_STREAM_FLAG_RT_PROCESS),
                                                      params, 1)
                                  : -1;
        pw_thread_loop_unlock(loop);
        if (result != 0)
        {
            OXRF_LOGE("PipeWire: cannot open a %u Hz x%u playback stream", newRate, newChannels);
            return false;
        }
        OXRF_LOGI("headset audio: %u Hz, %u channels", newRate, newChannels);
        return true;
    }
};

AudioOutput::AudioOutput() : impl_(std::make_unique<Impl>()) {}

AudioOutput::~AudioOutput() { Stop(); }

void AudioOutput::Write(const float* samples, size_t frameCount, uint32_t sampleRate, uint16_t channels)
{
    if (!samples || frameCount == 0 || channels == 0)
    {
        return;
    }
    if (sampleRate != impl_->rate || channels != impl_->channels)
    {
        if (!impl_->OpenStream(sampleRate, channels))
        {
            return;
        }
    }
    std::lock_guard<std::mutex> lock(impl_->mutex);
    const size_t capacity = impl_->ring.size();
    const size_t count = std::min(frameCount * channels, capacity);
    const float* source = samples + (frameCount * channels - count);
    if (impl_->fill + count > capacity)
    {
        const size_t drop = impl_->fill + count - capacity; // overflow: drop the oldest
        impl_->readPos = (impl_->readPos + drop) % capacity;
        impl_->fill -= drop;
    }
    size_t writePos = (impl_->readPos + impl_->fill) % capacity;
    for (size_t i = 0; i < count; ++i)
    {
        impl_->ring[writePos] = source[i];
        writePos = (writePos + 1) % capacity;
    }
    impl_->fill += count;
}

void AudioOutput::Stop()
{
    if (!impl_)
    {
        return;
    }
    impl_->CloseStream();
    if (impl_->loop)
    {
        pw_thread_loop_stop(impl_->loop);
        pw_thread_loop_destroy(impl_->loop);
        impl_->loop = nullptr;
    }
    if (impl_->initialized)
    {
        pw_deinit();
        impl_->initialized = false;
    }
    impl_->rate = 0;
    impl_->channels = 0;
}

#else // no PipeWire at build time

struct AudioOutput::Impl
{
    bool warned = false;
};

AudioOutput::AudioOutput() : impl_(std::make_unique<Impl>()) {}
AudioOutput::~AudioOutput() = default;

void AudioOutput::Write(const float*, size_t, uint32_t, uint16_t)
{
    if (!impl_->warned)
    {
        impl_->warned = true;
        OXRF_LOGW("headset audio received but this build has no PipeWire support");
    }
}

void AudioOutput::Stop() {}

#endif

} // namespace oxr::frame
