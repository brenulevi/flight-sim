#include "landing_gear.h"

#include <algorithm>
#include <cmath>
#include <glm/common.hpp>
#include <glm/geometric.hpp>
#include <glm/gtc/quaternion.hpp>

#include "flight_model.h"
#include "terrain/airfield.h"
#include "terrain/terrain.h"

namespace LandingGear
{
    float steeringAngle(float rudder, float speed)
    {
        return rudder * glm::radians(std::lerp(26.0f, 3.5f, glm::smoothstep(3.0f, 24.0f, speed)));
    }

    glm::quat wheelRotation(const Aircraft& aircraft, std::size_t wheel, float steering)
    {
        const auto mount = aircraft.gearRotations[wheel];
        if (!(aircraft.steerableGear & (1u << wheel))) return mount;
        return mount * glm::angleAxis(-steering, glm::vec3{0, 1, 0});
    }

    float tireGroundReach(const Aircraft& aircraft, std::size_t wheel, glm::quat bodyRotation, float steering)
    {
        if (aircraft.gearRotations[wheel] == neutralPartRotation) return tireRadius;
        const auto axle = bodyRotation * wheelRotation(aircraft, wheel, steering) * glm::vec3{1, 0, 0};
        return tireRadius * std::sqrt(std::max(0.0f, 1.0f - axle.y * axle.y)) + tireHalfWidth * std::abs(axle.y);
    }

    Forces calculate(const Terrain& terrain, const BodyState& body, Aircraft& aircraft)
    {
        constexpr float maxSinkSpeed = 8.0f;
        Forces result;
        aircraft.grounded = false;
        const auto rotation = body.transform.rotation;
        constexpr glm::vec3 up{0, 1, 0};
        const auto origin = body.transform.position;
        if (aircraft.crashed || (rotation * up).y < 0.45f) return result;

        const auto nose = rotation * glm::vec3{0, 0, -1};
        const auto heading = glm::normalize(glm::vec3{nose.x, 0, nose.z});
        const auto center = origin + rotation * body.centerOfMass;
        const float steering = steeringAngle(aircraft.manualYaw, std::hypot(body.linearVelocity.x, body.linearVelocity.z));
        for (std::size_t i = 0; i < std::min<std::size_t>(aircraft.wheelCount, maxWheels); ++i)
        {
            const auto wheel = 1u << i;
            if ((aircraft.failedGear & wheel) || !(aircraft.installedGear & wheel)) continue;
            const auto hub = origin + rotation * aircraft.gearHubs[i];
            const float rayLength = tireGroundReach(aircraft, i, rotation, steering) + probeStartAboveHub;
            const auto start = hub + up * probeStartAboveHub;
            const auto hit = terrain.trace(start, start - up * rayLength);
            if (!hit) continue;

            const float compression = rayLength * (1.0f - hit->fraction);
            const auto point = start - up * (rayLength * hit->fraction);
            const auto arm = point - center;
            const auto velocity = body.linearVelocity + glm::cross(body.angularVelocity, arm);
            // Yield before the airframe touches down so a hard impact still reaches the crush model.
            if (compression > maxCompression || velocity.y < -maxSinkSpeed)
            {
                aircraft.failedGear |= wheel;
                continue;
            }
            const bool standardWheel = aircraft.standardGear & wheel;
            const float spring = standardWheel ? 52000.0f : 34000.0f;
            const float damping = standardWheel ? 4100.0f : 2900.0f;
            const float maxLoad = standardWheel ? 34000.0f : 22000.0f;
            const float load = std::clamp(spring * compression - damping * velocity.y, 0.0f, maxLoad);
            result.compression[i] = compression;
            if (load <= 0.0f) continue;
            aircraft.grounded = true;

            const auto authored = aircraft.gearRotations[i];
            // The stock wheels steer in the ground plane. Angled mounts follow their own rolling direction.
            auto forward = heading;
            if (authored == neutralPartRotation)
            {
                if (aircraft.steerableGear & wheel) forward = glm::angleAxis(-steering, up) * heading;
            }
            else
            {
                const auto wheelForward = rotation * wheelRotation(aircraft, i, steering) * glm::vec3{0, 0, -1};
                const glm::vec3 flat{wheelForward.x, 0, wheelForward.z};
                if (glm::dot(flat, flat) > 1e-6f) forward = glm::normalize(flat);
            }
            const auto right = glm::cross(forward, up);
            const float speed = glm::dot(velocity, forward);
            const float lateralSpeed = glm::dot(velocity, right);
            const float rolling = load * (standardWheel && aircraft.wheelBrake ? 0.70f : 0.025f);
            const float grip = load * (terrain.hasAirfield() && Airfield::paved(point.x, point.z) ? 0.82f : 0.58f);
            const float drag = std::clamp(speed * 6500.0f, -rolling, rolling);
            auto tireForce = -forward * drag - right * (lateralSpeed * 5300.0f);
            const float demand = glm::length(tireForce);
            if (demand > grip) tireForce *= grip / demand;
            const auto force = up * load + tireForce;
            result.force += force;
            result.torque += glm::cross(arm, force);
        }
        return result;
    }
}
