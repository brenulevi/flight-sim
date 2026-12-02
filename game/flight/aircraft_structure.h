#pragma once

#include "airplane_mesh.h"
#include "aircraft_layout.h"
#include "flight_model.h"

class AircraftBlueprint;

struct AircraftFragment
{
    VoxelGrid voxels;
    float density;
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
    glm::vec3 center; // Aircraft-local, control surfaces at neutral.
    glm::ivec3 cell;
    std::uint8_t part;
    std::uint8_t material;
    float crushForce;
};

// Damage and connectivity are CPU-only and can be tested without a graphics context.
class AircraftStructure
{
public:
    static constexpr float fatalAirframeFraction = 0.35f;
    static constexpr float fatalMassFraction = 0.40f;
    explicit AircraftStructure(const AircraftBlueprint* blueprint = nullptr);
    void reset();
    const AircraftLayout& layout() const { return layout_; }
    const std::array<glm::vec3, AircraftLayout::partCount>& pivots() const { return pivots_; }
    glm::quat controlRotation(std::size_t part, const ControlSurfaces& deflection) const;
    glm::vec3 mountPoint(AircraftAttachment attachment) const;
    std::size_t damageMaskSize() const { return damageMaskSize_; }
    std::vector<std::uint8_t> damageMask() const;
    bool applyDamageMask(std::span<const std::uint8_t> mask, std::vector<AircraftVoxel>& chips);
    // Removes a sphere per part (points are in each part's rest frame), then separates loose pieces.
    bool cut(const std::array<glm::vec3,7>& points, float radius, std::vector<AircraftFragment>& fragments);
    std::size_t cutSphere(const std::array<glm::vec3,7>& points, float radius);
    bool remove(std::size_t part, glm::ivec3 cell);
    // Connectivity pass: pieces no longer attached to the airframe become fragments.
    std::vector<AircraftFragment> separate();
    std::vector<StructuralVoxel> voxels() const;
    std::size_t count() const;
    static float crushForce(std::size_t part, glm::vec3 center);
    void updateAircraft(Aircraft& aircraft) const;
    std::vector<BoxCollider> colliders() const;
    const VoxelGrid& part(std::size_t index) const { return parts_.at(index); }
    float mass() const;
    float partMass(std::size_t part) const;
    bool fatalDamage() const;
    // Visits every surviving voxel once; no flood fill, remeshing, or collision shapes.
    std::vector<AircraftVoxel> obliterate();

private:
    std::array<VoxelGrid,7> original_;
    std::array<VoxelGrid,7> parts_;
    std::array<float,7> densities_{};
    AircraftLayout layout_;
    std::array<glm::vec3, AircraftLayout::partCount> pivots_ = AirplaneMesh::partOrigins;
    std::array<float, AircraftIntegrity::sectionsPerWing * 2> wingAreaScales_{};
    std::array<float, 4> controlAreaScales_{1, 1, 1, 1};
    bool authored_ = false;
    float originalMass_ = Aircraft::mass;
    std::size_t damageMaskSize_ = 0;
};
