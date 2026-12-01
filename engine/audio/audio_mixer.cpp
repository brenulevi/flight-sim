#include "audio_mixer.h"

#include <algorithm>
#include <array>
#include <vector>

#include <miniaudio.h>

namespace
{
    constexpr std::size_t maxVoices = 64;

    void configureSource(ma_sound& sound, const AudioSource& source)
    {
        ma_sound_set_spatialization_enabled(&sound, source.spatial);
        ma_sound_set_position(&sound, source.position.x, source.position.y, source.position.z);
        ma_sound_set_velocity(&sound, source.velocity.x, source.velocity.y, source.velocity.z);
        ma_sound_set_min_distance(&sound, std::max(0.1f, source.referenceDistance));
        ma_sound_set_pitch(&sound, std::max(0.05f, source.pitch));
        ma_sound_set_volume(&sound, std::clamp(source.gain, 0.0f, 1.0f));
    }
}

struct AudioMixer::Impl
{
    struct Voice
    {
        ma_sound sound{};
        bool active = false;
        Loop loop = Loop::invalid;

        void release()
        {
            if (!active) return;
            ma_sound_uninit(&sound);
            active = false;
            loop = Loop::invalid;
        }
    };

    ma_engine engine{};
    std::vector<std::unique_ptr<ma_sound>> clips;
    std::array<Voice, maxVoices> voices;
    std::uint32_t nextLoop = 0;
    Output output;
    bool ready = false;

    explicit Impl(Output output) : output(output)
    {
        auto config = ma_engine_config_init();
        config.noDevice = output == Output::offline;
        config.channels = 2;
        if (config.noDevice) config.sampleRate = 48000;
        config.defaultVolumeSmoothTimeInPCMFrames = 128;
        ready = ma_engine_init(&config, &engine) == MA_SUCCESS;
    }

    ~Impl()
    {
        if (!ready) return;
        for (auto& voice : voices) voice.release();
        for (auto& clip : clips) ma_sound_uninit(clip.get());
        ma_engine_uninit(&engine);
    }

    Voice* start(Clip clip, const AudioSource& source, bool looping)
    {
        const auto index = static_cast<std::uint32_t>(clip);
        if (index == 0 || index > clips.size()) return nullptr;
        for (auto& voice : voices)
        {
            if (voice.active && voice.loop == Loop::invalid && ma_sound_at_end(&voice.sound)) voice.release();
            if (voice.active) continue;

            if (ma_sound_init_copy(&engine, clips[index - 1].get(), 0, nullptr, &voice.sound) != MA_SUCCESS)
                return nullptr;
            voice.active = true;
            ma_sound_set_attenuation_model(&voice.sound, ma_attenuation_model_exponential);
            ma_sound_set_rolloff(&voice.sound, 1.3f);
            ma_sound_set_looping(&voice.sound, looping);
            configureSource(voice.sound, source);
            if (ma_sound_start(&voice.sound) != MA_SUCCESS)
            {
                voice.release();
                return nullptr;
            }
            return &voice;
        }
        return nullptr;
    }

    Voice* find(Loop loop)
    {
        if (loop == Loop::invalid) return nullptr;
        const auto voice = std::ranges::find(voices, loop, &Voice::loop);
        return voice == voices.end() ? nullptr : &*voice;
    }
};

AudioMixer::AudioMixer(Output output) : impl_(std::make_unique<Impl>(output)) {}
AudioMixer::~AudioMixer() = default;

bool AudioMixer::available() const { return impl_->ready; }

AudioMixer::Clip AudioMixer::loadClip(const std::filesystem::path& path)
{
    if (!available()) return Clip::invalid;
    auto clip = std::make_unique<ma_sound>();
    constexpr auto flags = MA_SOUND_FLAG_DECODE;
#ifdef _WIN32
    const auto result = ma_sound_init_from_file_w(&impl_->engine, path.c_str(), flags, nullptr, nullptr, clip.get());
#else
    const auto result = ma_sound_init_from_file(&impl_->engine, path.c_str(), flags, nullptr, nullptr, clip.get());
#endif
    if (result != MA_SUCCESS) return Clip::invalid;
    impl_->clips.push_back(std::move(clip));
    return static_cast<Clip>(impl_->clips.size());
}

void AudioMixer::setListener(AudioVector position, AudioVector forward, AudioVector up, AudioVector velocity)
{
    if (!available()) return;
    auto* engine = &impl_->engine;
    ma_engine_listener_set_position(engine, 0, position.x, position.y, position.z);
    ma_engine_listener_set_direction(engine, 0, forward.x, forward.y, forward.z);
    ma_engine_listener_set_world_up(engine, 0, up.x, up.y, up.z);
    ma_engine_listener_set_velocity(engine, 0, velocity.x, velocity.y, velocity.z);
}

void AudioMixer::play(Clip clip, const AudioSource& source) { impl_->start(clip, source, false); }

AudioMixer::Loop AudioMixer::startLoop(Clip clip, const AudioSource& source)
{
    auto* voice = impl_->start(clip, source, true);
    if (!voice) return Loop::invalid;
    if (++impl_->nextLoop == 0) ++impl_->nextLoop;
    voice->loop = static_cast<Loop>(impl_->nextLoop);
    return voice->loop;
}

void AudioMixer::updateLoop(Loop loop, const AudioSource& source)
{
    if (auto* voice = impl_->find(loop)) configureSource(voice->sound, source);
}

void AudioMixer::stopLoop(Loop loop)
{
    if (auto* voice = impl_->find(loop)) voice->release();
}

std::size_t AudioMixer::mixStereo(std::span<float> samples)
{
    if (!available() || impl_->output != Output::offline || samples.size() < 2) return 0;
    ma_uint64 frames = 0;
    ma_engine_read_pcm_frames(&impl_->engine, samples.data(), samples.size() / 2, &frames);
    return static_cast<std::size_t>(frames);
}
