#pragma once

#include <glm/vec3.hpp>
#include <entt/entity/entity.hpp>

enum class WorldSound { gun, dirt, metal, crash, explosion };

struct WorldSoundEvent
{
    WorldSound kind;
    glm::vec3 position;
    entt::entity source = entt::null;
    float strength = 1;
};
