#pragma once

#include <optional>
#include <string_view>
#include "physics/physics_world.h"

struct WeaponDefinition
{
    std::string_view name = "7.7 MM";
    float muzzleSpeed = 1260;       // m/s relative to the muzzle
    float projectileMass = 0.500f; // kg
    float roundsPerSecond = 35;
    float lifetime = 4;
    float aircraftCutRadius = 0.18f;
    float terrainCutRadius = 0.46f; // Terrain's smallest cells are 50 cm.
    int ammunition = 1200;
};

namespace Ballistics
{
    inline constexpr glm::vec3 gravity{0,-9.81f,0};
    inline constexpr glm::vec3 muzzleOffset{0,-0.12f,-4.3f};
    glm::vec3 muzzlePosition(const BodyState& body);
    glm::vec3 muzzleVelocity(const BodyState& body);
    glm::vec3 position(glm::vec3 origin, glm::vec3 velocity, float seconds);
    struct Solution { glm::vec3 direction; float seconds; };
    // Earliest intercept under gravity, with inherited shooter velocity and a
    // constant-velocity target. No solution is offered beyond projectile lifetime.
    std::optional<Solution> intercept(glm::vec3 origin, glm::vec3 inheritedVelocity,
                                      glm::vec3 target, glm::vec3 targetVelocity,
                                      const WeaponDefinition& weapon);
}
