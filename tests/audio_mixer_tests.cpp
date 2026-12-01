#include "audio/audio_mixer.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <stdexcept>

namespace
{
    using Block = std::array<float, 4800 * 2>;

    void require(bool condition, const char* message)
    {
        if (!condition) throw std::runtime_error(message);
    }

    void mix(AudioMixer& mixer, Block& samples)
    {
        require(mixer.mixStereo(samples) == samples.size() / 2, "Offline mixer did not return a full stereo block");
        require(std::ranges::all_of(samples, [](float value) { return std::isfinite(value); }),
                "Offline mixer produced invalid samples");
    }

    float energy(const Block& samples, std::size_t channel)
    {
        float result = 0;
        for (std::size_t i = channel; i < samples.size(); i += 2) result += samples[i] * samples[i];
        return result;
    }
}

int main(int argc, char** argv)
{
    try
    {
        require(argc == 2, "Expected the game audio asset directory");
        AudioMixer mixer(AudioMixer::Output::offline);
        require(mixer.available(), "Could not initialize the offline mixer");
        const std::filesystem::path assets{argv[1]};
        Block samples;

        // Exercise decoding and playback for every shipped sound.
        for (const auto* name : {"propeller.wav", "wind.wav", "gun.wav", "dirt_hit.wav", "metal_hit.wav", "crash.wav"})
        {
            const auto clip = mixer.loadClip(assets / name);
            require(clip != AudioMixer::Clip::invalid, "Could not decode a shipped sound");
            mixer.play(clip, {.gain = 0.6f, .spatial = false});
            mix(mixer, samples);
            require(energy(samples, 0) > 0.05f, "A shipped sound produced silence");
            for (int i = 0; i < 26; ++i) mix(mixer, samples);
            require(energy(samples, 0) < 0.0001f, "One-shot sound did not finish");
        }

        const auto engine = mixer.loadClip(assets / "propeller.wav");
        mixer.setListener({}, {0,0,-1}, {0,1,0}, {});
        AudioSource source{.position = {15,0,-5}, .gain = 0.5f, .referenceDistance = 10};
        const auto loop = mixer.startLoop(engine, source);
        require(loop != AudioMixer::Loop::invalid, "Could not start a sound loop");
        for (int i = 0; i < 20; ++i) mix(mixer, samples);
        const float nearEnergy = energy(samples, 0) + energy(samples, 1);
        require(nearEnergy > 0.05f && energy(samples, 1) > energy(samples, 0) * 1.5f,
                "Loop did not continue or pan to the right");

        source.position = {-15,0,-5};
        mixer.updateLoop(loop, source);
        mix(mixer, samples);
        require(energy(samples, 0) > energy(samples, 1) * 1.5f, "Moving the source did not pan it to the left");

        source.position = {-180,0,-60};
        mixer.updateLoop(loop, source);
        mix(mixer, samples);
        mix(mixer, samples);
        require(energy(samples, 0) + energy(samples, 1) < nearEnergy * 0.03f, "Distance did not attenuate the loop");

        mixer.stopLoop(loop);
        mix(mixer, samples);
        require(energy(samples, 0) < 0.0001f && energy(samples, 1) < 0.0001f, "Stopped loop kept playing");
        std::cout << "Audio assets, looping, one-shots, spatial panning and attenuation passed\n";
        return EXIT_SUCCESS;
    }
    catch (const std::exception& error)
    {
        std::cerr << error.what() << '\n';
        return EXIT_FAILURE;
    }
}
