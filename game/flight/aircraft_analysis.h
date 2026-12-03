#pragma once

#include <span>
#include <string>
#include <vector>
#include <glm/mat3x3.hpp>

#include "flight_model.h"

class AircraftBlueprint;

// One voxel of a design at its neutral position. group 0 is the fixed airframe.
struct DesignVoxel
{
    glm::vec3 center;
    std::uint8_t voxel;
    std::uint8_t group;
};

namespace AircraftAnalysis
{
    struct MassSummary
    {
        float mass = 0;
        glm::vec3 center{0};
        glm::mat3 inertia{0}; // About center.
    };

    struct Hinge
    {
        glm::vec3 point{0};
        glm::vec3 axis{1, 0, 0};
        bool attached = false; // The group touches the fixed airframe.
    };

    MassSummary massProperties(std::span<const DesignVoxel> voxels, float cellSize);
    // Finds the lifting panels, splits them into spanwise strips and fills the
    // whole-aircraft lift parameters of the model.
    void liftingSurfaces(std::span<const DesignVoxel> voxels, float cellSize, AeroModel& model);
    void summarizeLift(AeroModel& model, float span);
    void bodyDrag(std::span<const DesignVoxel> voxels, float cellSize, AeroModel& model);
    // Fits a hinge along the boundary between a control group and the fixed airframe.
    Hinge fitHinge(std::span<const DesignVoxel> voxels, std::uint8_t group, float cellSize);
    // Thin-airfoil flap effectiveness for a control surface covering this share of the chord.
    float flapEffectiveness(float chordFraction);
    // Eigenvalues ascending, eigenvectors as matrix columns.
    void symmetricEigen(const glm::mat3& matrix, glm::vec3& values, glm::mat3& vectors);
    std::vector<DesignVoxel> designVoxels(const AircraftBlueprint& blueprint);
}

struct ControlReport
{
    glm::vec3 hingePoint{0};
    glm::vec3 hingeAxis{1, 0, 0};
    glm::vec3 effect{0}; // Pitch, roll and yaw moment per radian at the reference airspeed (N m).
    glm::vec3 mix{0};
    std::size_t voxels = 0;
    bool attached = false;
};

struct PropellerReport
{
    glm::vec3 mount{0};
    glm::vec3 direction{0, 0, -1};
    float staticThrust = 0; // N at sea level.
    float power = 0;        // W from the shared engine power.
};

// Design figures for the workshop. Moments use body axes about the center of mass.
struct AircraftReport
{
    static constexpr float referenceSpeed = 150.0f / 3.6f;
    float mass = 0;
    glm::vec3 centerOfMass{0};
    glm::mat3 inertia{0};
    float wingArea = 0;      // Horizontal lifting area.
    float span = 0;
    float aspectRatio = 0;
    float meanChord = 0;
    float wingLoading = 0;   // kg/m^2
    float staticThrust = 0;
    float thrustToWeight = 0;
    glm::vec3 thrustMoment{0}; // About the center of mass at full static thrust.
    float stallSpeed = 0;    // m/s, level flight at sea level; zero without lift.
    std::optional<glm::vec3> neutralPoint;
    float staticMargin = 0;  // Share of the mean chord; positive is stable.
    std::optional<float> trimCommand; // Pitch command for level flight at 1.3 x stall speed.
    glm::vec3 authority{0};  // Peak pitch, roll and yaw acceleration at the reference speed (rad/s^2).
    std::size_t voxels = 0;
    std::size_t looseVoxels = 0;
    std::vector<glm::vec3> looseCenters;
    std::vector<ControlReport> controls;
    std::vector<PropellerReport> propellers;
    float enginePower = 0;   // W, all engines.
    int fuelCapacity = 0;    // Liters.
    int ammoCapacity = 0;    // Standard rounds.
    std::vector<std::string> warnings;
    AeroModel model;
    bool flightReady = false;
};

class AircraftStructure;
AircraftReport analyzeAircraft(const AircraftBlueprint& blueprint);
// The structure must have been built from the blueprint.
AircraftReport analyzeAircraft(const AircraftBlueprint& blueprint, const AircraftStructure& structure);
// Center of pressure along the body for an angle of attack (radians) at the reference speed.
std::optional<glm::vec3> centerOfPressure(const AeroModel& model, float angleOfAttack);
