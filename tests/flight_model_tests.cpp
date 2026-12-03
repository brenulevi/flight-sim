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

    void diagonalDiveReachesCursor()
    {
        entt::registry entities;
        PhysicsWorld physics(entities);
        AircraftStructure structure;
        const auto entity = entities.create();
        const Transform start{{0, 1800, 0}, glm::angleAxis(glm::radians(1.8f), glm::vec3{1, 0, 0})};
        entities.emplace<Transform>(entity, start);
        physics.attachCompound(entity, structure.colliders(), structure.mass(), {.damping = 0});
        constexpr int stepsPerSecond = static_cast<int>(1.0f / PhysicsWorld::fixedStep + 0.5f);
        struct Dive
        {
            float speed;
            float pitch;
            float heading;
            float eightSecondError;
        };
        const Dive dives[]{{35, -55, 45, 3}, {55, -55, 45, 5}, {90, -72, 75, 9}};
        for (const auto& dive : dives)
            for (const float side : {-1.0f, 1.0f})
            {
                Aircraft aircraft;
                structure.updateAircraft(aircraft);
                const float yaw = side * glm::radians(dive.heading);
                const float pitch = glm::radians(dive.pitch);
                aircraft.aim = {std::sin(yaw) * std::cos(pitch), std::sin(pitch), -std::cos(yaw) * std::cos(pitch)};
                physics.resetBody(entity, start, {0, 0, -dive.speed}, glm::vec3{0});
                for (int step = 1; step <= 14 * stepsPerSecond; ++step)
                {
                    physics.update(PhysicsWorld::fixedStep, [&](float seconds) { stepAircraft(physics, entity, aircraft, seconds); });
                    require(!aircraft.telemetry.stalled, "A steep diagonal cursor target stalled the airplane");
                    if (step != 8 * stepsPerSecond && step < 12 * stepsPerSecond) continue;
                    const auto nose = physics.bodyState(entity).transform.rotation * glm::vec3{0, 0, -1};
                    const float tolerance = step == 8 * stepsPerSecond ? dive.eightSecondError : 3.5f;
                    require(glm::dot(nose, aircraft.aim) > std::cos(glm::radians(tolerance)),
                            "The nose failed to converge on a lower-left or lower-right cursor target");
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

    void cursorCommandsRudderWithoutAilerons()
    {
        BodyState body{};
        body.transform.rotation = glm::angleAxis(glm::radians(-85.0f), glm::vec3{0, 0, 1});
        body.linearVelocity = body.transform.rotation * glm::vec3{0, 0, -55};
        Aircraft aircraft;
        for (auto& channel : aircraft.aero.controls)
            channel.mix.y = 0.0f;

        for (const float side : {-1.0f, 1.0f})
        {
            const float angle = side * glm::radians(20.0f);
            aircraft.aim = body.transform.rotation * glm::vec3{std::sin(angle), 0, -std::cos(angle)};
            const auto forces = calculateFlightForces(body, aircraft, PhysicsWorld::fixedStep);
            const auto torque = glm::conjugate(body.transform.rotation) * forces.torque;
            require(forces.surfaces.rudder * side > 0.03f && torque.y * side < -1.0f,
                    "A sideways cursor target did not yaw the banked aircraft with the rudder");
        }
    }

    void manualRudderWorksAtKnifeEdge()
    {
        entt::registry entities;
        PhysicsWorld physics(entities);
        AircraftStructure structure;
        const auto entity = entities.create();
        entities.emplace<Transform>(entity);
        physics.attachCompound(entity, structure.colliders(), structure.mass(), {.damping = 0});

        for (const float bank : {-1.0f, 1.0f})
        {
            const auto rotation = glm::angleAxis(bank * glm::half_pi<float>(), glm::vec3{0, 0, -1});
            const auto initialRight = rotation * glm::vec3{1, 0, 0};
            for (const float rudder : {-1.0f, 1.0f})
            {
                Aircraft aircraft;
                structure.updateAircraft(aircraft);
                aircraft.keyboardSteering = true;
                aircraft.manualYaw = rudder;
                physics.resetBody(entity, {{0, 1000, 0}, rotation}, {0, 0, -65}, glm::vec3{0});

                constexpr int steps = static_cast<int>(0.6f / PhysicsWorld::fixedStep);
                for (int step = 0; step < steps; ++step)
                {
                    physics.update(PhysicsWorld::fixedStep, [&](float seconds) { stepAircraft(physics, entity, aircraft, seconds); });
                    const auto attitude = physics.bodyState(entity).transform.rotation;
                    const auto right = attitude * glm::vec3{1, 0, 0};
                    const auto nose = attitude * glm::vec3{0, 0, -1};
                    const auto bankReference = glm::normalize(initialRight - nose * glm::dot(initialRight, nose));
                    require(glm::dot(right, bankReference) > glm::cos(glm::radians(15.0f)),
                            "The rudder assist rolled the wings toward level");
                    if (step == steps / 3)
                        require(rudder * glm::dot(nose, initialRight) > glm::sin(glm::radians(0.5f)),
                                "Rudder input at 90 degrees of bank did not yaw promptly");
                }
                const auto nose = physics.bodyState(entity).transform.rotation * glm::vec3{0, 0, -1};
                require(rudder * glm::dot(nose, initialRight) > glm::sin(glm::radians(4.0f)),
                        "The rudder did not yaw toward the commanded side while banked 90 degrees");
            }
        }
    }

    void heldPitchStaysInsideFlightEnvelope()
    {
        entt::registry entities;
        PhysicsWorld physics(entities);
        AircraftStructure structure;
        const auto entity = entities.create();
        const Transform start{{0, 1500, 0}, glm::angleAxis(glm::radians(1.8f), glm::vec3{1, 0, 0})};
        entities.emplace<Transform>(entity, start);
        physics.attachCompound(entity, structure.colliders(), structure.mass(), {.damping = 0});
        constexpr int stepsPerSecond = static_cast<int>(1.0f / PhysicsWorld::fixedStep + 0.5f);

        for (const float command : {-1.0f, 1.0f})
            for (const float speed : {35.0f, 45.0f, 60.0f, 80.0f, 110.0f})
            {
                Aircraft aircraft;
                structure.updateAircraft(aircraft);
                aircraft.keyboardSteering = true;
                aircraft.manualPitch = command;
                aircraft.throttle = aircraft.enginePower = 1.0f;
                physics.resetBody(entity, start, {0, 0, -speed}, glm::vec3{0});

                float peakLoad = 0.0f;
                const int steps = (command > 0.0f ? 20 : 6) * stepsPerSecond;
                for (int step = 0; step < steps; ++step)
                {
                    physics.update(PhysicsWorld::fixedStep, [&](float seconds) { stepAircraft(physics, entity, aircraft, seconds); });
                    require(!aircraft.telemetry.stalled, "Holding a pitch key stalled the airplane");
                    peakLoad = std::max(peakLoad, command * aircraft.telemetry.loadFactor);
                }
                require(peakLoad < (command > 0.0f ? 8.3f : 3.6f), "Holding a pitch key exceeded the load limit");
                require(peakLoad > 1.0f, "The pitch key produced too little response");
                if (command > 0.0f && speed >= 80.0f)
                    require(peakLoad > 4.0f, "Holding nose-up pitch produced too little lift at high speed");
            }
    }

    void cursorPitchKeepsAuthorityAtStall()
    {
        const BodyState body{.linearVelocity = {0, -11, -55}};
        Aircraft aircraft;
        aircraft.aero.criticalAlpha = 0.15f;
        constexpr float diagonal = 0.70710678f;
        aircraft.aim = {0, diagonal, -diagonal};
        const auto forces = calculateFlightForces(body, aircraft, PhysicsWorld::fixedStep);
        require(forces.telemetry.stalled && forces.torque.x > 0.0f,
                "The angle-of-attack limit overrode a nose-up cursor target");
    }

    void heldPitchCompletesInsideLoop()
    {
        entt::registry entities;
        PhysicsWorld physics(entities);
        AircraftStructure structure;
        const auto entity = entities.create();
        const Transform start{{0, 1000, 0}, glm::angleAxis(glm::radians(1.8f), glm::vec3{1, 0, 0})};
        entities.emplace<Transform>(entity, start);
        physics.attachCompound(entity, structure.colliders(), structure.mass(), {.damping = 0});
        physics.resetBody(entity, start, {0, 0, -75}, glm::vec3{0});

        Aircraft aircraft;
        structure.updateAircraft(aircraft);
        aircraft.keyboardSteering = aircraft.pitchAimLocked = true;
        aircraft.manualPitch = 1.0f;
        aircraft.throttle = aircraft.enginePower = 1.0f;
        float lastAngle = 0.0f;
        float loopAngle = 0.0f;
        float peakLoad = 0.0f;
        constexpr int steps = static_cast<int>(18.0f / PhysicsWorld::fixedStep);
        for (int step = 0; step < steps && loopAngle < glm::two_pi<float>(); ++step)
        {
            physics.update(PhysicsWorld::fixedStep, [&](float seconds) { stepAircraft(physics, entity, aircraft, seconds); });
            const auto body = physics.bodyState(entity);
            const auto velocity = body.linearVelocity;
            const float angle = std::atan2(velocity.y, -velocity.z);
            loopAngle += std::remainder(angle - lastAngle, glm::two_pi<float>());
            lastAngle = angle;
            peakLoad = std::max(peakLoad, aircraft.telemetry.loadFactor);
            require(!aircraft.telemetry.stalled, "The aircraft stalled during a powered loop");
            require(std::abs(velocity.x) < 0.15f * glm::length(velocity), "The aircraft yawed out of the loop plane");
        }
        require(loopAngle >= glm::two_pi<float>() && peakLoad > 4.0f,
                "Holding nose-up pitch did not complete a high-load inside loop");
    }

    void recoversFromFlatSpin()
    {
        entt::registry entities;
        PhysicsWorld physics(entities);
        AircraftStructure structure;
        const auto entity = entities.create();
        entities.emplace<Transform>(entity);
        physics.attachCompound(entity, structure.colliders(), structure.mass(), {.damping = 0});

        for (const float side : {-1.0f, 1.0f})
        {
            Aircraft aircraft;
            structure.updateAircraft(aircraft);
            aircraft.keyboardSteering = aircraft.pitchAimLocked = true;
            aircraft.manualPitch = -1.0f;
            physics.resetBody(entity, {{0, 1000, 0}, {1, 0, 0, 0}}, {side * 7.0f, -26, -6}, {0, side * 1.2f, 0});
            constexpr int steps = static_cast<int>(4.0f / PhysicsWorld::fixedStep);
            for (int step = 0; step < steps; ++step)
            {
                physics.update(PhysicsWorld::fixedStep, [&](float seconds) { stepAircraft(physics, entity, aircraft, seconds); });
                if (step == 0) require(aircraft.telemetry.stalled && aircraft.recovering,
                                       "The spin scenario did not start in stall recovery");
            }
            const auto body = physics.bodyState(entity);
            require(!aircraft.telemetry.stalled && !aircraft.recovering && glm::length(body.angularVelocity) < 0.45f,
                    "The airplane failed to break a flat spin and regain controlled flight");
        }
    }

    void sustainedCursorTurnKeepsWingsAttached()
    {
        entt::registry entities;
        PhysicsWorld physics(entities);
        AircraftStructure structure;
        const auto entity = entities.create();
        const Transform start{{0, 1000, 0}, glm::angleAxis(glm::radians(1.8f), glm::vec3{1, 0, 0})};
        entities.emplace<Transform>(entity, start);
        physics.attachCompound(entity, structure.colliders(), structure.mass(), {.damping = 0});

        for (const float side : {-1.0f, 1.0f})
        {
            Aircraft aircraft;
            structure.updateAircraft(aircraft);
            physics.resetBody(entity, start, {0, 0, -55}, glm::vec3{0});
            constexpr int steps = static_cast<int>(8.0f / PhysicsWorld::fixedStep + 0.5f);
            for (int step = 0; step < steps; ++step)
            {
                const auto nose = physics.bodyState(entity).transform.rotation * glm::vec3{0, 0, -1};
                const float heading = std::atan2(nose.x, -nose.z) + side * glm::radians(35.0f);
                aircraft.aim = {std::sin(heading), 0, -std::cos(heading)};
                physics.update(PhysicsWorld::fixedStep, [&](float seconds) { stepAircraft(physics, entity, aircraft, seconds); });
                require(!aircraft.telemetry.stalled, "A sustained level cursor turn stalled the airplane");
            }
            const auto track = aircraft.telemetry.track;
            require(side * std::atan2(track.x, -track.z) > glm::radians(90.0f),
                    "The airplane failed to sustain the requested turn");
        }
    }

    void cursorRecoversFromBankedStall()
    {
        entt::registry entities;
        PhysicsWorld physics(entities);
        AircraftStructure structure;
        const auto entity = entities.create();
        entities.emplace<Transform>(entity);
        physics.attachCompound(entity, structure.colliders(), structure.mass(), {.damping = 0});

        for (const float side : {-1.0f, 1.0f})
        {
            Aircraft aircraft;
            structure.updateAircraft(aircraft);
            const auto bank = glm::angleAxis(glm::radians(side * 65.0f), glm::vec3{0, 0, -1});
            const auto attack = glm::angleAxis(glm::radians(40.0f), glm::vec3{-1, 0, 0});
            const auto slip = glm::angleAxis(glm::radians(-side * 25.0f), glm::vec3{0, -1, 0});
            physics.resetBody(entity, {{0, 1000, 0}, bank}, bank * attack * slip * glm::vec3{0, 0, -65}, glm::vec3{0});
            const float pitch = glm::radians(-15.0f);
            aircraft.aim = {0, std::sin(pitch), -std::cos(pitch)};

            const auto advance = [&] {
                physics.update(PhysicsWorld::fixedStep, [&](float seconds) { stepAircraft(physics, entity, aircraft, seconds); });
            };
            advance();
            require(aircraft.telemetry.stalled, "The recovery scenario did not start in a stall");
            constexpr int steps = static_cast<int>(1.5f / PhysicsWorld::fixedStep + 0.5f);
            for (int step = 1; step < steps; ++step) advance();
            require(!aircraft.telemetry.stalled && !aircraft.recovering &&
                    std::abs(aircraft.telemetry.angleOfAttack) < aircraft.aero.criticalAlpha * 0.60f,
                    "The airplane failed to recover promptly from a high-speed banked stall");
        }
    }

    void cursorSettlesAfterLargeHeadingChange()
    {
        entt::registry entities;
        PhysicsWorld physics(entities);
        AircraftStructure structure;
        const auto entity = entities.create();
        const Transform start{{0, 1000, 0}, glm::angleAxis(glm::radians(1.8f), glm::vec3{1, 0, 0})};
        entities.emplace<Transform>(entity, start);
        physics.attachCompound(entity, structure.colliders(), structure.mass(), {.damping = 0});

        constexpr int stepsPerSecond = static_cast<int>(1.0f / PhysicsWorld::fixedStep + 0.5f);
        for (const float side : {-1.0f, 1.0f})
        {
            Aircraft aircraft;
            structure.updateAircraft(aircraft);
            physics.resetBody(entity, start, {0, 0, -45}, glm::vec3{0});
            const float heading = glm::radians(side * 130.0f);
            aircraft.aim = {std::sin(heading), 0, -std::cos(heading)};

            for (int step = 1; step <= 16 * stepsPerSecond; ++step)
            {
                physics.update(PhysicsWorld::fixedStep, [&](float seconds) { stepAircraft(physics, entity, aircraft, seconds); });
                if (step >= 12 * stepsPerSecond)
                {
                    const auto rotation = physics.bodyState(entity).transform.rotation;
                    const auto nose = rotation * glm::vec3{0, 0, -1};
                    const auto up = rotation * glm::vec3{0, 1, 0};
                    require(glm::dot(nose, aircraft.aim) > std::cos(glm::radians(3.0f)) &&
                            up.y > std::cos(glm::radians(8.0f)),
                            "The airplane kept correcting back and forth after reaching a fixed cursor target");
                }
            }
        }
    }
}

int main()
{
    try
    {
        diagonalAimKeepsRollAuthority();
        descendingAimTurnsDuringRollIn();
        diagonalDiveReachesCursor();
        smallAimChangesRespondPromptly();
        manualRudderControlsYaw();
        manualRudderWorksAtKnifeEdge();
        cursorCommandsRudderWithoutAilerons();
        heldPitchStaysInsideFlightEnvelope();
        heldPitchCompletesInsideLoop();
        recoversFromFlatSpin();
        cursorPitchKeepsAuthorityAtStall();
        sustainedCursorTurnKeepsWingsAttached();
        cursorRecoversFromBankedStall();
        cursorSettlesAfterLargeHeadingChange();
        std::cout << "Flight aim, controls and stall recovery checks passed\n";
        return EXIT_SUCCESS;
    }
    catch (const std::exception& error)
    {
        std::cerr << error.what() << '\n';
        return EXIT_FAILURE;
    }
}
