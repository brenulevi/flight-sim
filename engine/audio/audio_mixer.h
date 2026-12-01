#pragma once

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <memory>
#include <span>

struct AudioVector
{
    float x = 0;
    float y = 0;
    float z = 0;
};

struct AudioSource
{
    AudioVector position;
    AudioVector velocity;
    float gain = 1;
    float pitch = 1;
    float referenceDistance = 1;
    bool spatial = true;
};

class AudioMixer
{
public:
    enum class Output { device, offline };
    enum class Clip : std::uint32_t { invalid };
    enum class Loop : std::uint32_t { invalid };

    explicit AudioMixer(Output output = Output::device);
    ~AudioMixer();
    bool available() const;

    // Loaded clips are retained by this mixer and shared by their playback voices.
    Clip loadClip(const std::filesystem::path& path);
    void setListener(AudioVector position, AudioVector forward, AudioVector up, AudioVector velocity);
    void play(Clip clip, const AudioSource& source);
    Loop startLoop(Clip clip, const AudioSource& source);
    void updateLoop(Loop loop, const AudioSource& source);
    void stopLoop(Loop loop);

    // Offline output writes interleaved stereo PCM at 48 kHz and returns the frame count.
    std::size_t mixStereo(std::span<float> samples);

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};
