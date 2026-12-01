#pragma once

#include <glm/vec3.hpp>
#include <entt/entity/entity.hpp>

enum class FlightSound { gun, dirt, metal, crash };

struct FlightSoundEvent
{
    FlightSound kind;
    glm::vec3 position;
    entt::entity source = entt::null;
    float strength = 1;
};
