#pragma once

#include <array>
#include <cstdint>
#include <span>
#include <vector>
#include <glm/mat3x3.hpp>
#include "physics/physics_world.h"
#include "aircraft_layout.h"
#include "landing_gear.h"

// A spanwise strip of a lifting surface. Its lift acts at the quarter chord and uses the
// local airflow at that point, so roll and pitch damping, dihedral and tail moments
// all follow from where the surfaces are.
struct AeroStrip
{
    glm::vec3 center{0};      // Quarter-chord point, aircraft-local, control surfaces at neutral.
    glm::vec3 normal{0, 1, 0};
    glm::vec3 chord{0, 0, -1}; // Toward the leading edge.
    float area = 0;            // m^2
    float liftSlope = 4.4f;    // per radian, from the surface aspect ratio
    float zeroLift = 0;        // Lift coefficient at zero angle of attack (camber).
    float criticalAlpha = 0.27f;
    float inducedDrag = 0.07f; // 1 / (pi e AR)
    float downwash = 0;        // Share of the body angle of attack cancelled by the main wing's wake.
    int control = -1;          // Control group that changes this strip's camber.
    float flapEffect = 0;      // Effective angle of attack per radian of deflection.
    std::uint8_t side = 2;     // 0 left, 1 right, 2 on the centerline.
};

// Command mixing of one control group. mix holds signed pitch, roll and yaw weights.
struct ControlChannel
{
    glm::vec3 mix{0};
    float maxDeflection = 0.45f;
};

// Propulsive power of the stock engine (W); a propeller's rating is relative to it.
inline constexpr float stockEnginePower = 225000.0f;

// One propeller. Its rating is its share of the engines' power relative to the stock engine.
struct EngineUnit
{
    glm::vec3 mount{0};
    glm::vec3 direction{0, 0, -1};
    float rating = 1;
    float health = 1;  // Zero once the propeller is torn off.
};

// Everything the flight model needs to know about an airframe, derived from its voxels.
struct AeroModel
{
    std::vector<AeroStrip> strips;
    std::vector<ControlChannel> controls;
    std::vector<EngineUnit> engines;
    glm::vec3 bodyDrag{0};     // Drag coefficient times projected area along body X, Y and Z.
    glm::vec3 bodyCenter{0};
    glm::mat3 inertia{1};      // Body axes, about the center of mass.
    glm::vec3 centerOfMass{0};
    float mass = 1;
    // Whole-aircraft lift for the flight assist: CL = zeroLift + liftSlope * alpha over referenceArea.
    float referenceArea = 0;
    float intactReferenceArea = 0;
    float span = 0;
    float meanChord = 0;
    float liftSlope = 0;
    float zeroLift = 0;
    float criticalAlpha = 0.27f;

    static const AeroModel& stock();
};

struct AircraftIntegrity
{
    std::array<float, 2> wings{1, 1}; // Surviving share of left and right lifting area.
    float engine = 1;
    float airframe = 1;
    float wingFraction(int side) const { return wings[static_cast<std::size_t>(side)]; }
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

// Normalized pilot commands in [-1, 1]. Positive commands raise the nose, roll right or
// yaw right. Each control group converts them to a deflection through its mix.
struct ControlSurfaces
{
    float elevator = 0.0f;
    float aileron = 0.0f;
    float rudder = 0.0f;
    glm::vec3 axes() const { return {elevator, aileron, rudder}; }
};

struct Aircraft
{
    static constexpr float mass = 1116.0f; // The stock airplane, pilot included.
    static constexpr double fuelKgPerLiter = 0.8;
    float currentMass = mass; // Includes the remaining fuel.
    AircraftIntegrity integrity;
    AeroModel aero = AeroModel::stock();
    std::optional<glm::vec3> thrustMount;
    std::array<glm::vec3, LandingGear::maxWheels> gearHubs = LandingGear::stockHubs();
    std::array<glm::quat, LandingGear::maxWheels> gearRotations = [] {
        std::array<glm::quat, LandingGear::maxWheels> rotations;
        rotations.fill(neutralPartRotation);
        return rotations;
    }();
    unsigned int wheelCount = LandingGear::hubs.size();
    unsigned int steerableGear = 1;
    unsigned int standardGear = LandingGear::stockStandardWheels;

    glm::vec3 aim{0.0f, 0.0f, -1.0f};
    float manualPitch = 0.0f;
    float manualRoll = 0.0f;
    float manualYaw = 0.0f;
    float throttle = 0.65f;
    float enginePower = 0.65f;
    std::optional<double> fuelLiters;
    std::uint8_t leakingTanks = 0; // A bit for each punctured fuel tank.
    std::uint8_t burningTanks = 0; // A bit for each fuel tank on fire.
    std::uint8_t detonatedBoxes = 0; // A bit for each ammunition box that blew up.
    bool keyboardSteering = false;
    bool autopilotSteering = false;
    bool pitchAimLocked = false;
    bool recovering = false;
    bool wheelBrake = false;
    bool grounded = false;
    std::uint8_t installedGear = LandingGear::stockWheels;
    std::uint8_t failedGear = 0;
    bool crashed = false;
    bool obliterated = false;
    ControlSurfaces surfaces;
    FlightTelemetry telemetry;

    double fuelMass() const { return fuelLiters.value_or(0.0) * fuelKgPerLiter; }
    float loadedMass() const;
    double fuelBurnLitersPerSecond() const;
    double fuelLeakLitersPerSecond() const;
    std::optional<double> fuelEnduranceSeconds() const;

    glm::vec3 steeringDirection(const glm::quat& orientation) const
    {
        return keyboardSteering ? orientation * glm::vec3{0, 0, -1} : aim;
    }
};

struct PlayerAircraft {};

struct FlightForces
{
    glm::vec3 force{0.0f};
    glm::vec3 torque{0.0f};
    FlightTelemetry telemetry;
    ControlSurfaces surfaces;
    bool recovering = false;
};

struct WingLiftSample
{
    glm::vec3 point{0};
    glm::vec3 force{0}; // Lift.
    glm::vec3 drag{0};
};

struct FlightForceSamples
{
    glm::vec3 thrustPoint{0};
    glm::vec3 thrust{0};
    std::vector<WingLiftSample> engines;
    std::vector<WingLiftSample> wingLift;
    WingLiftSample body;      // Drag of the fuselage and other blocks, at their centroid.
    glm::vec3 centerOfMass{0};
    glm::vec3 force{0};       // Total aerodynamic and thrust force.
    glm::vec3 torque{0};      // About the center of mass, world axes.
};

// Forces and moments in body axes; torque is about the center of mass.
struct AeroLoads
{
    glm::vec3 force{0};
    glm::vec3 torque{0};
    glm::vec3 lift{0};
    glm::vec3 bodyDrag{0};
};

// Deflection of each control group, in radians, for normalized pitch/roll/yaw commands.
void controlDeflections(const AeroModel& model, glm::vec3 commands, std::span<float> deflections);
// Aerodynamic loads in body axes for a body-frame velocity and angular velocity.
AeroLoads aerodynamicLoads(const AeroModel& model, glm::vec3 centerOfMass, glm::vec3 velocity,
                           glm::vec3 angularVelocity, float density, std::span<const float> deflections,
                           std::vector<WingLiftSample>* samples = nullptr);
// Thrust of one engine at full throttle, in newtons, before throttle and health.
float engineThrust(const EngineUnit& engine, float airspeed, float densityRatio);

// The airplane's local axes point right (+X), up (+Y), and forward (-Z).
FlightForces calculateFlightForces(const BodyState& body, const Aircraft& aircraft, float seconds,
                                   FlightForceSamples* samples = nullptr);
void stepAircraft(PhysicsWorld& physics, entt::entity entity, Aircraft& aircraft, float seconds);
