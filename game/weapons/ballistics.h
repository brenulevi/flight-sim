#pragma once

#include <optional>
#include <string_view>
#include "physics/physics_world.h"

struct WeaponDefinition
{
    std::string_view name;
    float muzzleSpeed = 0;      // m/s relative to the muzzle
    float projectileMass = 0;   // kg
    float roundsPerSecond = 0;
    float lifetime = 0;
    float vehicleCutRadius = 0;
    float terrainCutRadius = 0;
    int ammunition = 0;
    glm::vec3 muzzleOffset{0.0f};
    glm::vec3 muzzleDirection{0, 0, -1}; // Unit vector in vehicle space.
    std::optional<int> carriedRounds; // Total aboard including the loaded rounds, if limited.
};

namespace Ballistics
{
    inline constexpr glm::vec3 gravity{0,-9.81f,0};
    glm::vec3 muzzlePosition(const BodyState& body, const WeaponDefinition& weapon);
    glm::vec3 muzzleVelocity(const BodyState& body, const WeaponDefinition& weapon);
    glm::vec3 launchVelocity(const BodyState& body, const WeaponDefinition& weapon);
    glm::vec3 position(glm::vec3 origin, glm::vec3 velocity, float seconds);
    struct Solution { glm::vec3 direction; float seconds; };
    // Earliest intercept under gravity, with inherited shooter velocity and a
    // constant-velocity target. No solution is offered beyond projectile lifetime.
    std::optional<Solution> intercept(glm::vec3 origin, glm::vec3 inheritedVelocity,
                                      glm::vec3 target, glm::vec3 targetVelocity,
                                      const WeaponDefinition& weapon);
}
