#pragma once

#include "flight_model.h"

class Terrain;

// Supplies aim and throttle to the same flight model used by the player.
class AircraftAutopilot
{
public:
    static constexpr float patrolRadius = 600.0f;
    static constexpr float terrainClearance = 300.0f;
    static constexpr float cruiseSpeed = 55.0f;

    AircraftAutopilot(const Terrain& terrain, glm::vec3 center, float minimumAltitude);
    void update(Aircraft& aircraft, const BodyState& body, const Terrain& terrain) const;
    float cruiseAltitude() const { return cruiseAltitude_; }
    const glm::vec3& center() const { return center_; }

private:
    glm::vec3 center_;
    float cruiseAltitude_;
};
