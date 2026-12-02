#include "aircraft_autopilot.h"

#include <algorithm>
#include <cmath>
#include <glm/gtc/constants.hpp>

#include "terrain/terrain.h"

namespace
{
    constexpr glm::vec3 worldUp{0, 1, 0};

    glm::vec3 horizontalUnit(glm::vec3 direction, glm::vec3 fallback)
    {
        direction.y = 0;
        const float length = glm::length(direction);
        return length > 0.01f ? direction / length : fallback;
    }
}

AircraftAutopilot::AircraftAutopilot(const Terrain& terrain, glm::vec3 center, float minimumAltitude)
    : center_(center), cruiseAltitude_(minimumAltitude)
{
    // Survey the patrol and a margin for turn transients before spawning at cruise altitude.
    constexpr float spacing = 50.0f;
    constexpr float extent = patrolRadius + 250.0f;
    for (float z = -extent; z <= extent; z += spacing)
        for (float x = -extent; x <= extent; x += spacing)
            cruiseAltitude_ = std::max(cruiseAltitude_, terrain.solidCeiling(center.x + x, center.z + z) + terrainClearance);
}

void AircraftAutopilot::update(Aircraft& aircraft, const BodyState& body, const Terrain& terrain) const
{
    if (aircraft.crashed || aircraft.obliterated) return;
    const auto& position = body.transform.position;
    const auto forward = body.transform.rotation * glm::vec3{0, 0, -1};
    const auto track = horizontalUnit(body.linearVelocity, horizontalUnit(forward, {0, 0, -1}));
    const auto right = glm::cross(track, worldUp);
    const auto radial = horizontalUnit(position - center_, -right);
    const float radius = std::hypot(position.x - center_.x, position.z - center_.z);
    const auto tangent = glm::cross(radial, worldUp);
    const auto course = glm::normalize(tangent + radial * std::clamp((patrolRadius - radius) / 200.0f, -2.0f, 2.0f));
    const float courseError = std::atan2(glm::dot(course, right), glm::dot(course, track));
    const float speed = glm::length(body.linearVelocity);
    const float horizontalSpeed = std::hypot(body.linearVelocity.x, body.linearVelocity.z);
    // Feed forward the circle's turn rate, then correct drift without abrupt bank commands.
    float turn = std::clamp((horizontalSpeed / patrolRadius + 0.5f * courseError) / 1.05f, -0.25f, 0.25f);

    float safeAltitude = cruiseAltitude_;
    float nearestGround = terrain.solidCeiling(position.x, position.z);
    // Check a corridor along the current flight path; the survey is only a coarse initial plan.
    const float lookAhead = std::max(horizontalSpeed, cruiseSpeed) * 12.0f;
    for (int sample = 0; sample <= 12; ++sample)
    {
        const auto point = position + track * (lookAhead * sample / 12.0f);
        for (const float offset : {-35.0f, 0.0f, 35.0f})
        {
            const auto probe = point + right * offset;
            const float ground = terrain.solidCeiling(probe.x, probe.z);
            safeAltitude = std::max(safeAltitude, ground + terrainClearance);
            if (sample <= 2) nearestGround = std::max(nearestGround, ground);
        }
    }
    float climb = std::clamp((safeAltitude - position.y) * 0.12f, -3.0f, 6.0f);
    const bool low = position.y - nearestGround < 120.0f;
    const bool slow = speed < 40.0f || aircraft.telemetry.stalled || aircraft.recovering;
    if (low) { turn = 0; climb = 6.0f; }
    if (slow)
    {
        // Unload and level the wings to regain speed before resuming the patrol.
        turn = 0;
        climb = low ? 0.0f : -2.0f;
    }
    const auto heading = track * std::cos(turn) + right * std::sin(turn);
    aircraft.aim = glm::normalize(heading + worldUp * (climb / std::max(horizontalSpeed, 25.0f)));
    aircraft.autopilotSteering = true;
    aircraft.throttle = slow || low ? 1.0f : std::clamp(0.65f + (cruiseSpeed - speed) * 0.06f + climb * 0.035f, 0.15f, 1.0f);
    aircraft.keyboardSteering = false;
    aircraft.manualRoll = aircraft.manualPitch = aircraft.manualYaw = 0;
}
