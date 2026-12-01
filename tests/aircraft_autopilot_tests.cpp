#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <stdexcept>

#include "flight/aircraft_autopilot.h"
#include "flight/aircraft_structure.h"
#include "terrain/terrain.h"
#include <entt/entity/registry.hpp>

namespace
{
    void require(bool value, const char* message)
    {
        if (!value) throw std::runtime_error(message);
    }

    void recoveryCommands()
    {
        Terrain terrain(42617u);
        AircraftAutopilot pilot(terrain, {600, 0, 0}, 700);
        BodyState body{};
        body.transform.position = {0, pilot.cruiseAltitude(), 0};
        body.linearVelocity = {0, 0, -55};
        Aircraft aircraft;
        aircraft.manualPitch = aircraft.manualRoll = aircraft.manualYaw = 1;
        aircraft.keyboardSteering = true;
        pilot.update(aircraft, body, terrain);
        require(!aircraft.keyboardSteering && aircraft.manualPitch == 0 && aircraft.manualRoll == 0 && aircraft.manualYaw == 0,
                "Autopilot retained manual control inputs");
        require(aircraft.aim.x > 0 && std::abs(aircraft.aim.y) < 0.001f, "Patrol did not begin with a level right turn");

        body.transform.position.y = terrain.solidCeiling(0, 0) + 70;
        pilot.update(aircraft, body, terrain);
        require(aircraft.aim.y > 0.05f && std::abs(aircraft.aim.x) < 0.001f && aircraft.throttle == 1,
                "Low altitude did not command wings-level climb and full power");

        body.transform.position.y = pilot.cruiseAltitude();
        body.linearVelocity = {0, 0, -30};
        aircraft.telemetry.stalled = true;
        pilot.update(aircraft, body, terrain);
        require(aircraft.aim.y < 0 && std::abs(aircraft.aim.x) < 0.001f && aircraft.throttle == 1,
                "Stall recovery did not unload, level the wings, and add power");
    }

    void sustainedPatrol(std::uint32_t seed, glm::vec3 center, float heading)
    {
        entt::registry entities;
        PhysicsWorld physics(entities);
        Terrain terrain(seed);
        AircraftStructure structure;
        AircraftAutopilot pilot(terrain, center, 0);
        const glm::vec3 direction{std::sin(heading), 0, -std::cos(heading)};
        const auto right = glm::cross(direction, glm::vec3{0, 1, 0});
        auto position = center - right * AircraftAutopilot::patrolRadius;
        position.y = pilot.cruiseAltitude();
        const auto entity = entities.create();
        const auto rotation = glm::quatLookAtRH(direction, glm::vec3{0, 1, 0}) *
                              glm::angleAxis(glm::radians(1.8f), glm::vec3{1, 0, 0});
        entities.emplace<Transform>(entity, Transform{position, rotation});
        auto& aircraft = entities.emplace<Aircraft>(entity);
        structure.updateAircraft(aircraft);
        physics.attachCompound(entity, structure.colliders(), Aircraft::mass, {.damping=0});
        aircraft.aerodynamicReferenceCenter = physics.bodyState(entity).centerOfMass;
        physics.resetBody(entity, {position, rotation}, direction * AircraftAutopilot::cruiseSpeed, glm::vec3{0});
        float minClearance = 10000;
        float maxRadiusError = 0;
        float minSpeed = 10000;
        float angleTraveled = 0;
        auto previousRadial = -right;
        for (int frame = 0; frame < 300 * 120; ++frame)
        {
            physics.update(PhysicsWorld::fixedStep, [&](float seconds) {
                pilot.update(aircraft, physics.bodyState(entity), terrain);
                stepAircraft(physics, entity, aircraft, seconds);
            });
            const auto body = physics.bodyState(entity);
            const auto p = body.transform.position;
            const float clearance = p.y - terrain.solidCeiling(p.x, p.z);
            minClearance = std::min(minClearance, clearance);
            minSpeed = std::min(minSpeed, glm::length(body.linearVelocity));
            const float radius = std::hypot(p.x - center.x, p.z - center.z);
            maxRadiusError = std::max(maxRadiusError, std::abs(radius - AircraftAutopilot::patrolRadius));
            const auto radial = glm::normalize(glm::vec3{p.x - center.x, 0, p.z - center.z});
            angleTraveled += std::atan2(glm::cross(previousRadial, radial).y, glm::dot(previousRadial, radial));
            previousRadial = radial;
            if (!std::isfinite(clearance) || clearance < 100 || radius > 1200 || minSpeed < 35)
            {
                std::cerr << "seed " << seed << " time " << frame / 120.0f << " clearance " << clearance
                          << " radius " << radius << " speed " << glm::length(body.linearVelocity) << '\n';
                throw std::runtime_error("AI patrol lost terrain clearance, orbit, or safe airspeed");
            }
        }
        std::cout << "seed " << seed << ": 300 s, min clearance " << minClearance << " m, min speed " << minSpeed
                  << " m/s, max radius error " << maxRadiusError << " m, orbit angle " << angleTraveled << '\n';
        require(std::abs(angleTraveled) > 12.0f, "AI failed to complete repeated patrol circuits");
    }
}

int main()
{
    try
    {
        recoveryCommands();
        sustainedPatrol(42617u, {600, 0, -180}, -0.5f);
        sustainedPatrol(1234u, {-2000, 0, 1500}, 1.2f);
        sustainedPatrol(98765u, {3500, 0, -4000}, -2.4f);
        return EXIT_SUCCESS;
    }
    catch (const std::exception& error)
    {
        std::cerr << error.what() << '\n';
        return EXIT_FAILURE;
    }
}
