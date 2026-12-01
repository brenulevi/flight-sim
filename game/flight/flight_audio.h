#pragma once

#include <map>
#include <vector>
#include <entt/entity/fwd.hpp>

#include "audio/audio_mixer.h"
#include "flight_sound.h"

class FlightWorld;
class PerspectiveCamera;

class FlightAudio
{
public:
    FlightAudio();
    bool available() const { return mixer_.available(); }
    void enqueue(const FlightSoundEvent& event);
    void update(const FlightWorld& world, const entt::registry& entities, const PerspectiveCamera& camera,
                float seconds, bool chase, bool hasPilot);

private:
    struct CrashCue
    {
        glm::vec3 position;
        float remaining;
    };

    void playEvents(glm::vec3 listener, entt::entity localPilot, bool chase);

    AudioMixer mixer_;
    AudioMixer::Clip propeller_ = AudioMixer::Clip::invalid;
    AudioMixer::Clip wind_ = AudioMixer::Clip::invalid;
    AudioMixer::Clip gun_ = AudioMixer::Clip::invalid;
    AudioMixer::Clip dirt_ = AudioMixer::Clip::invalid;
    AudioMixer::Clip metal_ = AudioMixer::Clip::invalid;
    AudioMixer::Clip crash_ = AudioMixer::Clip::invalid;
    AudioMixer::Loop windLoop_ = AudioMixer::Loop::invalid;
    std::map<entt::entity, AudioMixer::Loop> engineLoops_;
    std::vector<FlightSoundEvent> events_;
    std::vector<CrashCue> recentCrashes_;
};
