#include "flight_audio.h"

#include <algorithm>
#include <cmath>
#include <iostream>
#include <glm/geometric.hpp>

#include "flight_world.h"
#include "rendering/perspective_camera.h"

namespace
{
    AudioVector audioVector(glm::vec3 value) { return {value.x, value.y, value.z}; }
    constexpr float audibleRange = 700.0f;
}

FlightAudio::FlightAudio()
{
    if (!available())
    {
        std::clog << "MineFlight audio could not open an output device\n";
        return;
    }

    const auto load = [&](const char* name) {
        const auto clip = mixer_.loadClip(std::filesystem::path{MINE_FLIGHT_AUDIO_DIR} / name);
        if (clip == AudioMixer::Clip::invalid) std::clog << "MineFlight could not load sound " << name << '\n';
        return clip;
    };
    propeller_ = load("propeller.wav");
    wind_ = load("wind.wav");
    gun_ = load("gun.wav");
    dirt_ = load("dirt_hit.wav");
    metal_ = load("metal_hit.wav");
    crash_ = load("crash.wav");
    explosion_ = load("explosion.wav");
}

void FlightAudio::enqueue(const WorldSoundEvent& event)
{
    if (events_.size() < 96) events_.push_back(event);
}

void FlightAudio::update(const FlightWorld& world, const entt::registry& entities, const PerspectiveCamera& camera,
                         float seconds, bool chase, bool hasPilot)
{
    if (!available()) return;

    const auto localPilot = world.aircraft().entity();
    const auto listener = camera.position();
    const auto& view = camera.view();
    const auto forward = -glm::vec3{view[0][2], view[1][2], view[2][2]};
    const auto up = glm::vec3{view[0][1], view[1][1], view[2][1]};
    const auto velocity = hasPilot && chase ? world.bodyState(world.aircraft()).linearVelocity : glm::vec3{0};
    mixer_.setListener(audioVector(listener), audioVector(forward), audioVector(up), audioVector(velocity));

    const auto aircraft = entities.view<const Aircraft, const Transform>();
    const auto audible = [&](entt::entity plane) {
        if (!hasPilot || !aircraft.contains(plane)) return false;
        const auto& state = aircraft.get<const Aircraft>(plane);
        if (state.obliterated || state.integrity.engine <= 0.01f ||
            (state.crashed && state.enginePower <= 0.015f)) return false;
        return (plane == localPilot && chase) ||
            glm::distance(listener, aircraft.get<const Transform>(plane).position) < audibleRange;
    };
    std::erase_if(engineLoops_, [&](const auto& entry) {
        if (audible(entry.first)) return false;
        mixer_.stopLoop(entry.second);
        return true;
    });

    if (propeller_ != AudioMixer::Clip::invalid)
    {
        for (const auto plane : aircraft)
        {
            if (!audible(plane)) continue;
            const auto& state = aircraft.get<const Aircraft>(plane);
            const auto& pose = aircraft.get<const Transform>(plane);
            const float power = std::clamp(state.enginePower * state.integrity.engine, 0.0f, 1.0f);
            const bool local = plane == localPilot && chase;
            const float fade = state.crashed ? std::clamp(state.enginePower * 5.0f, 0.0f, 1.0f) : 1.0f;
            AudioSource source{
                .position = audioVector(pose.position + pose.rotation * glm::vec3{0,0,-2}),
                .velocity = audioVector(world.bodyState(plane).linearVelocity),
                .gain = (0.22f + 0.33f * power) * state.integrity.engine * fade * (local ? 0.72f : 1.0f),
                .pitch = 0.70f + 0.72f * std::sqrt(power),
                .referenceDistance = 24.0f,
                .spatial = !local
            };
            if (auto loop = engineLoops_.find(plane); loop != engineLoops_.end()) mixer_.updateLoop(loop->second, source);
            else if (const auto voice = mixer_.startLoop(propeller_, source); voice != AudioMixer::Loop::invalid)
                engineLoops_.emplace(plane, voice);
        }
    }

    const auto& state = world.aircraft().state();
    const float airflow = hasPilot && chase && !state.crashed ?
        std::clamp((state.telemetry.airspeed - 12.0f) / 110.0f, 0.0f, 1.0f) : 0.0f;
    if (airflow > 0.0f)
    {
        const AudioSource source{.gain = 0.32f * airflow * airflow, .pitch = 0.85f + 0.35f * airflow, .spatial = false};
        if (windLoop_ == AudioMixer::Loop::invalid) windLoop_ = mixer_.startLoop(wind_, source);
        else mixer_.updateLoop(windLoop_, source);
    }
    else if (windLoop_ != AudioMixer::Loop::invalid)
    {
        mixer_.stopLoop(windLoop_);
        windLoop_ = AudioMixer::Loop::invalid;
    }

    for (auto& crash : recentCrashes_) crash.remaining -= seconds;
    std::erase_if(recentCrashes_, [](const CrashCue& crash) { return crash.remaining <= 0; });
    playEvents(listener, localPilot, chase);
    events_.clear();
}

void FlightAudio::playEvents(glm::vec3 listener, entt::entity localPilot, bool chase)
{
    for (const auto& event : events_)
    {
        const bool localGun = event.kind == WorldSound::gun && event.source == localPilot && chase;
        const float range = event.kind == WorldSound::explosion ? 2.0f * audibleRange : audibleRange;
        if (!localGun && glm::distance(listener, event.position) >= range) continue;
        AudioSource source{.position = audioVector(event.position), .spatial = !localGun};
        switch (event.kind)
        {
        case WorldSound::gun:
            source.gain = localGun ? 0.30f : 0.53f;
            source.referenceDistance = 42;
            mixer_.play(gun_, source);
            break;
        case WorldSound::dirt:
            source.gain = 0.30f;
            source.referenceDistance = 23;
            mixer_.play(dirt_, source);
            break;
        case WorldSound::metal:
            source.gain = 0.30f;
            source.referenceDistance = 26;
            mixer_.play(metal_, source);
            break;
        case WorldSound::crash:
            if (std::ranges::any_of(recentCrashes_, [&](const auto& crash) {
                return glm::distance(event.position, crash.position) < 18;
            })) break;
            recentCrashes_.push_back({event.position, 0.65f});
            source.gain = 0.9f * event.strength;
            source.referenceDistance = 54;
            mixer_.play(crash_, source);
            break;
        case WorldSound::explosion:
            // Loud and heard from far off, so it carries over the engine and wind.
            source.gain = event.strength;
            source.referenceDistance = 90;
            mixer_.play(explosion_, source);
            break;
        }
    }
}
