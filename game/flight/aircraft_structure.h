#pragma once

#include <span>
#include <vector>
#include "airplane_mesh.h"
#include "aircraft_analysis.h"
#include "aircraft_layout.h"
#include "flight_model.h"

class AircraftBlueprint;

// Density (kg/m^3) of every voxel byte.
const std::array<float, 256>& voxelDensities();

struct AircraftFragment
{
    VoxelGrid voxels;
    std::size_t part;
};

struct AircraftVoxel
{
    glm::vec3 center;
    std::uint8_t material;
    std::size_t part;
};

// A surviving structural element. Crush force is the load (N) this voxel's cross-section
// carries while it is plastically crushed; its crush energy is that force times its length.
struct StructuralVoxel
{
    glm::vec3 center; // Original voxel grid coordinates.
    glm::vec3 restCenter; // Aircraft-local position at the authored neutral pose.
    glm::ivec3 cell;
    std::uint8_t part;
    std::uint8_t material;
    float crushForce;
};

// The flying airframe built from a blueprint. Part 0 is the fixed airframe and part k is
// control group k - 1, rotating about its hinge. Damage and connectivity are CPU-only and
// can be tested without a graphics context.
class AircraftStructure
{
public:
    static constexpr float fatalAirframeFraction = 0.35f;
    static constexpr float fatalMassFraction = 0.40f;
    // A null blueprint builds the stock airplane.
    explicit AircraftStructure(const AircraftBlueprint* blueprint = nullptr);
    void reset();
    const AircraftLayout& layout() const { return layout_; }
    bool stockAppearance() const { return stock_; }
    std::size_t partCount() const { return parts_.size(); }
    std::span<const glm::vec3> pivots() const { return pivots_; }
    glm::vec3 hingeAxis(std::size_t part) const { return restRotation(part) * axes_.at(part); }
    glm::quat restRotation(std::size_t part) const;
    glm::vec3 restPoint(std::size_t part, glm::vec3 point) const;
    glm::quat controlRotation(std::size_t part, const ControlSurfaces& commands) const;
    std::vector<glm::quat> rotations(const ControlSurfaces& commands) const;
    std::size_t damageMaskSize() const { return damageMaskSize_; }
    std::vector<std::uint8_t> damageMask() const;
    bool applyDamageMask(std::span<const std::uint8_t> mask, std::vector<AircraftVoxel>& chips);
    // Removes a sphere per part (points are in each part's rest frame), then separates loose pieces.
    bool cut(std::span<const glm::vec3> points, float radius, std::vector<AircraftFragment>& fragments);
    std::size_t cutSphere(std::span<const glm::vec3> points, float radius);
    bool remove(std::size_t part, glm::ivec3 cell);
    // Connectivity pass: pieces no longer attached to the airframe become fragments.
    std::vector<AircraftFragment> separate();
    std::vector<StructuralVoxel> voxels() const;
    std::vector<DesignVoxel> designVoxels() const;
    std::size_t count() const;
    static float crushForce(std::uint8_t material, bool movable);
    void updateAircraft(Aircraft& aircraft) const;
    // Flight properties of the surviving structure.
    AeroModel aeroModel() const;
    std::vector<BoxCollider> colliders() const;
    const VoxelGrid& part(std::size_t index) const { return parts_.at(index); }
    float mass() const;
    float partMass(std::size_t part) const;
    bool fatalDamage() const;
    // Visits every surviving voxel once; no flood fill, remeshing, or collision shapes.
    std::vector<AircraftVoxel> obliterate();
    std::span<const ControlReport> controls() const { return controls_; }
    std::span<const EngineReport> engines() const { return engineReports_; }
    std::optional<glm::vec3> wheelHub(std::size_t wheel) const;
    std::size_t engineCore(std::size_t engine) const { return engines_.at(engine).core.size(); }
    bool engineAttached(std::size_t engine) const;
    std::optional<std::size_t> engineAt(const AircraftVoxel& voxel) const;

private:
    struct EngineDesign
    {
        glm::vec3 mount;
        glm::ivec3 cell; // Part 0 cell.
        std::vector<glm::ivec3> core;
    };
    struct WheelDesign
    {
        glm::vec3 hub;
        glm::ivec3 cell;
    };
    glm::ivec3 frameCell(glm::vec3 point) const;
    std::optional<glm::ivec3> anchor() const;

    std::vector<VoxelGrid> original_;
    std::vector<VoxelGrid> parts_;
    AircraftLayout layout_;
    std::vector<glm::vec3> pivots_;
    std::vector<glm::vec3> axes_;
    std::vector<float> rotationSigns_;
    std::vector<ControlChannel> channels_;
    std::vector<ControlReport> controls_;
    std::vector<EngineDesign> engines_;
    std::vector<EngineReport> engineReports_;
    std::vector<WheelDesign> wheels_;
    std::optional<glm::ivec3> seat_;
    std::array<float, 2> intactWingArea_{};
    float intactReferenceArea_ = 0;
    float originalMass_ = Aircraft::mass;
    std::size_t originalAirframe_ = 0;
    std::size_t damageMaskSize_ = 0;
    bool camberedWings_ = false;
    bool stock_ = false;
};
