#pragma once

#include <array>
#include "physics/physics_world.h"

struct WingSection
{
    float fraction = 1.0f;
    glm::vec3 center{0};
};

struct AircraftIntegrity
{
    static constexpr int sectionsPerWing = 6;
    std::array<WingSection, sectionsPerWing * 2> wings{};
    glm::vec3 referenceWingCenter{0,-0.125f,-0.26f};
    std::array<float, 2> ailerons{1,1};
    float elevator = 1;
    float rudder = 1;
    float engine = 1;
    float airframe = 1;

    AircraftIntegrity()
    {
        for (int side=0; side<2; ++side) for (int i=0; i<sectionsPerWing; ++i)
            wings[side*sectionsPerWing+i].center = {(side ? 1.0f : -1.0f)*(0.55f+(i+0.5f)*3.9f/sectionsPerWing),-0.125f,-0.26f};
    }
    float wingFraction(int side) const
    {
        float sum=0;
        for (int i=0; i<sectionsPerWing; ++i) sum+=wings[side*sectionsPerWing+i].fraction;
        return sum/sectionsPerWing;
    }
};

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
    float currentMass = mass;
    AircraftIntegrity integrity;
    glm::vec3 aerodynamicReferenceCenter{0};

    glm::vec3 aim{0.0f, 0.0f, -1.0f};
    float manualPitch = 0.0f;
    float manualRoll = 0.0f;
    float manualYaw = 0.0f;
    float throttle = 0.65f;
    float enginePower = 0.65f;
    float stallAimPitch = 0.0f;
    bool keyboardSteering = false;
    bool autopilotSteering = false;
    bool pitchAimLocked = false;
    bool recovering = false;
    bool crashed = false;
    bool obliterated = false;
    ControlSurfaces surfaces;
    FlightTelemetry telemetry;

    glm::vec3 steeringDirection(const glm::quat& orientation) const
    {
        return keyboardSteering ? orientation * glm::vec3{0, 0, -1} : aim;
    }
};

struct PlayerAircraft {};

struct ReplicatedFlightPose { BodyState body; };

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
