#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <exception>
#include <iostream>
#include <stdexcept>

#include <entt/entity/registry.hpp>

#include "flight/flight_model.h"
#include "flight/aircraft_structure.h"

namespace
{
    void require(bool value, const char* message)
    {
        if (!value) throw std::runtime_error(message);
    }

    void diagonalAimKeepsRollAuthority()
    {
        for (const float heading : {0.0f, 1.2f, -2.4f})
        {
            BodyState body{};
            body.transform.position.y = 1000.0f;
            body.transform.rotation = glm::angleAxis(heading, glm::vec3{0, 1, 0});
            body.linearVelocity = body.transform.rotation * glm::vec3{0, 0, -55};
            for (const float pitch : {0.3f, 0.0f, -0.15f, -0.3f, -0.6f, -1.0f})
            {
                float rightAileron = 0.0f;
                for (const float side : {1.0f, -1.0f})
                {
                    Aircraft aircraft;
                    const float yaw = side * 0.4f;
                    aircraft.aim = body.transform.rotation * glm::vec3{
                        std::sin(yaw) * std::cos(pitch), std::sin(pitch),
                        -std::cos(yaw) * std::cos(pitch)};
                    const auto forces = calculateFlightForces(body, aircraft, PhysicsWorld::fixedStep);
                    require(forces.surfaces.aileron * side > 0.01f,
                            "Diagonal aim lost roll authority above or below the horizon");
                    const auto torque = glm::conjugate(body.transform.rotation) * forces.torque;
                    require(torque.z * side < -1.0f, "Diagonal aim produced roll torque in the wrong direction");
                    if (side > 0.0f) rightAileron = forces.surfaces.aileron;
                    else require(std::abs(rightAileron + forces.surfaces.aileron) < 0.0001f,
                                 "Left and right aim produced asymmetric roll commands");
                }

                Aircraft centered;
                centered.aim = body.transform.rotation * glm::vec3{0, std::sin(pitch), -std::cos(pitch)};
                require(std::abs(calculateFlightForces(body, centered, PhysicsWorld::fixedStep).surfaces.aileron) < 0.0001f,
                        "Vertically centered aim introduced an unwanted roll command");
            }
        }
    }

    void descendingAimTurnsDuringRollIn()
    {
        entt::registry entities;
        PhysicsWorld physics(entities);
        AircraftStructure structure;
        const auto entity = entities.create();
        const Transform start{{0, 1000, 0}, glm::angleAxis(glm::radians(1.8f), glm::vec3{1, 0, 0})};
        entities.emplace<Transform>(entity, start);
        Aircraft aircraft;
        structure.updateAircraft(aircraft);
        physics.attachCompound(entity, structure.colliders(), Aircraft::mass, {.damping = 0});
        for (const float side : {1.0f, -1.0f, 0.0f})
        {
            physics.resetBody(entity, start, {0, 0, -55}, glm::vec3{0});
            aircraft.surfaces = {};
            aircraft.telemetry = {};
            aircraft.recovering = false;
            const float yaw = side * glm::radians(35.0f);
            const float pitch = glm::radians(-40.0f);
            aircraft.aim = {std::sin(yaw) * std::cos(pitch), std::sin(pitch), -std::cos(yaw) * std::cos(pitch)};
            constexpr int stepsPerSecond = static_cast<int>(1.0f / PhysicsWorld::fixedStep + 0.5f);
            const auto stepFlight = [&](float seconds) { stepAircraft(physics, entity, aircraft, seconds); };
            for (int step = 0; step < stepsPerSecond; ++step)
            {
                physics.update(PhysicsWorld::fixedStep, stepFlight);
            }
            const auto body = physics.bodyState(entity);
            const float heading = std::atan2(body.linearVelocity.x, -body.linearVelocity.z);
            const auto right = body.transform.rotation * glm::vec3{1, 0, 0};
            require(body.linearVelocity.y < -0.5f, "A below-horizon aim did not descend");
            if (side == 0.0f)
            {
                require(std::abs(heading) < glm::radians(1.0f) && std::abs(right.y) < 0.02f,
                        "A straight descent banked or changed heading");
            }
            else
            {
                require(-right.y * side > 0.5f, "A diagonal descent failed to bank into the turn");
                require(heading * side > glm::radians(3.0f), "A diagonal descent dove before turning toward the aim");
            }
            // The nose leads the flight path in a steep dive, so give the steepening one more second.
            for (int step = 0; step < 6 * stepsPerSecond; ++step)
            {
                physics.update(PhysicsWorld::fixedStep, stepFlight);
            }
            const auto nose = physics.bodyState(entity).transform.rotation * glm::vec3{0, 0, -1};
            require(std::abs(std::atan2(nose.x, -nose.z) - yaw) < glm::radians(5.0f),
                    "The descending nose did not converge on the target heading");
            require(std::abs(std::asin(nose.y) - pitch) < glm::radians(8.0f),
                    "The descending nose did not converge on the target pitch");
        }
    }

    void smallAimChangesRespondPromptly()
    {
        entt::registry entities;
        PhysicsWorld physics(entities);
        AircraftStructure structure;
        const auto entity = entities.create();
        const Transform start{{0, 1000, 0}, glm::angleAxis(glm::radians(1.8f), glm::vec3{1, 0, 0})};
        entities.emplace<Transform>(entity, start);
        physics.attachCompound(entity, structure.colliders(), Aircraft::mass, {.damping = 0});
        constexpr int stepsPerSecond = static_cast<int>(1.0f / PhysicsWorld::fixedStep + 0.5f);
        for (const bool climb : {false, true})
        {
            Aircraft aircraft;
            structure.updateAircraft(aircraft);
            physics.resetBody(entity, start, {0, 0, -55}, glm::vec3{0});
            const float targetAngle = glm::radians(climb ? 8.0f : 5.0f);
            const float offset = std::sin(targetAngle);
            aircraft.aim = {climb ? 0.0f : offset, climb ? offset : 0.0f, -std::cos(targetAngle)};

            for (int step = 1; step <= 6 * stepsPerSecond; ++step)
            {
                physics.update(PhysicsWorld::fixedStep, [&](float seconds) { stepAircraft(physics, entity, aircraft, seconds); });
                // The aim commands the nose, not the flight path.
                const auto nose = physics.bodyState(entity).transform.rotation * glm::vec3{0, 0, -1};
                const float angle = climb ? std::asin(nose.y) : std::atan2(nose.x, -nose.z);
                require(!aircraft.telemetry.stalled, "A small aim change caused a stall");
                if (step == stepsPerSecond)
                    require(angle > glm::radians(climb ? 3.7f : 2.5f), "The nose responded too slowly to a small aim change");
                if (step == 6 * stepsPerSecond)
                    require(std::abs(angle - targetAngle) < glm::radians(1.0f), "The nose failed to settle on a small aim change");
            }
        }
    }

    void manualRudderControlsYaw()
    {
        const BodyState body{.linearVelocity = {0, 0, -55}};
        for (const float side : {-1.0f, 1.0f})
        {
            Aircraft aircraft;
            aircraft.keyboardSteering = true;
            aircraft.manualYaw = side;
            const auto commanded = calculateFlightForces(body, aircraft, PhysicsWorld::fixedStep);
            require(commanded.surfaces.rudder * side > 0.05f && commanded.torque.y * side < -1.0f,
                    "Manual rudder did not yaw the nose in the commanded direction");

            aircraft.manualYaw = 0.0f;
            aircraft.keyboardSteering = false;
            aircraft.surfaces = commanded.surfaces;
            const auto released = calculateFlightForces(body, aircraft, PhysicsWorld::fixedStep);
            require(std::abs(released.surfaces.rudder) < std::abs(commanded.surfaces.rudder),
                    "The rudder did not return toward neutral after release");
        }
    }
    // Holding full elevator either way flies the protected limits: no stall, and a load
    // factor that reaches the airplane's best turn without exceeding the g limits.
    void fullElevatorIsProtected()
    {
        constexpr int stepsPerSecond = static_cast<int>(1.0f / PhysicsWorld::fixedStep + 0.5f);
        for (const float pitchInput : {1.0f, -1.0f})
            for (const float speed : {45.0f, 60.0f, 80.0f, 110.0f})
            {
                entt::registry entities;
                PhysicsWorld physics(entities);
                AircraftStructure structure;
                const auto entity = entities.create();
                const Transform start{{0, 1500, 0}, glm::angleAxis(glm::radians(1.8f), glm::vec3{1, 0, 0})};
                entities.emplace<Transform>(entity, start);
                Aircraft aircraft;
                structure.updateAircraft(aircraft);
                physics.attachCompound(entity, structure.colliders(), Aircraft::mass, {.damping = 0});
                physics.resetBody(entity, start, {0, 0, -speed}, glm::vec3{0});
                aircraft.throttle = aircraft.enginePower = 1.0f;
                float peakLoad = 0, worstAlpha = 0;
                for (int step = 0; step < 6 * stepsPerSecond; ++step)
                {
                    aircraft.manualPitch = pitchInput;
                    aircraft.pitchAimLocked = aircraft.keyboardSteering = true;
                    aircraft.aim = physics.bodyState(entity).transform.rotation * glm::vec3{0, 0, -1};
                    physics.update(PhysicsWorld::fixedStep, [&](float seconds) { stepAircraft(physics, entity, aircraft, seconds); });
                    require(!aircraft.telemetry.stalled, "Full elevator stalled the airplane");
                    peakLoad = std::max(peakLoad, pitchInput * aircraft.telemetry.loadFactor);
                    worstAlpha = std::max(worstAlpha, std::abs(aircraft.telemetry.angleOfAttack));
                }
                std::cout << "full elevator " << pitchInput << " at " << speed << " m/s: peak load "
                          << peakLoad * pitchInput << " g, peak alpha " << glm::degrees(worstAlpha) << " deg\n";
                require(peakLoad < (pitchInput > 0 ? 8.3f : 3.6f), "Full elevator exceeded the load limit");
                if (pitchInput > 0 && speed >= 80.0f) require(peakLoad > 4.0f, "Full back elevator pulled too little");
            }
    }
}

int main()
{
    try
    {
        diagonalAimKeepsRollAuthority();
        descendingAimTurnsDuringRollIn();
        smallAimChangesRespondPromptly();
        manualRudderControlsYaw();
        fullElevatorIsProtected();
        std::cout << "Flight aim, manual rudder and full elevator checks passed\n";
        return EXIT_SUCCESS;
    }
    catch (const std::exception& error)
    {
        std::cerr << error.what() << '\n';
        return EXIT_FAILURE;
    }
}
