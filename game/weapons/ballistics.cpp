#include "ballistics.h"

#include <cmath>
#include <glm/geometric.hpp>

glm::vec3 Ballistics::muzzlePosition(const BodyState& body, const WeaponDefinition& weapon)
{
    return body.transform.position + body.transform.rotation * weapon.muzzleOffset;
}

glm::vec3 Ballistics::muzzleVelocity(const BodyState& body, const WeaponDefinition& weapon)
{
    return body.linearVelocity + glm::cross(body.angularVelocity,
        body.transform.rotation * (weapon.muzzleOffset - body.centerOfMass));
}

glm::vec3 Ballistics::launchVelocity(const BodyState& body, const WeaponDefinition& weapon)
{
    return muzzleVelocity(body, weapon) + body.transform.rotation * (weapon.muzzleDirection * weapon.muzzleSpeed);
}

glm::vec3 Ballistics::position(glm::vec3 origin, glm::vec3 velocity, float seconds)
{
    return origin + velocity * seconds + gravity * (0.5f * seconds * seconds);
}

std::optional<Ballistics::Solution> Ballistics::intercept(glm::vec3 origin, glm::vec3 inheritedVelocity,
    glm::vec3 target, glm::vec3 targetVelocity, const WeaponDefinition& weapon)
{
    if (weapon.muzzleSpeed <= 0 || weapon.lifetime <= 0 || glm::distance(origin,target) < 0.01f) return std::nullopt;
    const auto displacement = target - origin;
    const auto relativeVelocity = targetVelocity - inheritedVelocity;
    const auto required = [&](float t) { return displacement + relativeVelocity * t - gravity * (0.5f*t*t); };
    const auto error = [&](float t) {
        const auto r = required(t);
        return glm::dot(r,r) - weapon.muzzleSpeed * weapon.muzzleSpeed * t*t;
    };
    float low = 0;
    for (int sample = 1; sample <= 512; ++sample)
    {
        float high = weapon.lifetime * sample / 512.0f;
        if (error(high) <= 0)
        {
            for (int iteration = 0; iteration < 32; ++iteration)
            {
                const float middle = (low+high)*0.5f;
                if (error(middle) > 0) low = middle; else high = middle;
            }
            return Solution{glm::normalize(required(high)),high};
        }
        low = high;
    }
    return std::nullopt;
}
