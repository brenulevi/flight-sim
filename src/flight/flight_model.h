#pragma once

#include "physics/physics_world.h"

struct FlightTelemetry
{
    float airspeed = 0.0f;
    float angleOfAttack = 0.0f;
    float verticalSpeed = 0.0f;
    float loadFactor = 0.0f;
    glm::vec3 track{0.0f, 0.0f, -1.0f};
    bool stalled = false;
};

// Deflections in radians. Positive commands raise the nose or turn right.
struct ControlSurfaces
{
    float elevator = 0.0f;
    float aileron = 0.0f;
    float rudder = 0.0f;
};

struct Aircraft
{
    static constexpr float mass = 1050.0f;

    glm::vec3 aim{0.0f, 0.0f, -1.0f};
    float manualPitch = 0.0f;
    float manualRoll = 0.0f;
    float throttle = 0.65f;
    float enginePower = 0.65f;
    float stallAimPitch = 0.0f;
    bool keyboardSteering = false;
    bool recovering = false;
    bool crashed = false;
    ControlSurfaces surfaces;
    FlightTelemetry telemetry;

    glm::vec3 steeringDirection(const glm::quat& orientation) const
    {
        return keyboardSteering ? orientation * glm::vec3{0, 0, -1} : aim;
    }
};

struct FlightForces
{
    glm::vec3 force{0.0f};
    glm::vec3 torque{0.0f};
    FlightTelemetry telemetry;
    ControlSurfaces surfaces;
    bool recovering = false;
};

// The airplane's local axes point right (+X), up (+Y), and forward (-Z).
FlightForces calculateFlightForces(const BodyState& body, const Aircraft& aircraft, float seconds);
void stepAircraft(PhysicsWorld& physics, entt::entity entity, Aircraft& aircraft, float seconds);
