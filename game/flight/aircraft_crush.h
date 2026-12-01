#pragma once

#include <optional>
#include <unordered_map>
#include <vector>

#include "aircraft_structure.h"

class Terrain;

// Plastic crushing of the voxel airframe against terrain, evaluated once per physics step.
//
// Every voxel about to touch the ground is grouped by contact normal. A group's
// load capacity is the sum of the crush forces of the distinct voxel columns it
// presents to the ground (its contact area). If stopping the group's approach needs
// more impulse than that capacity, the structure yields: only the capacity is
// applied, the rigid contact is disabled for the step, and the voxels that end
// up inside the ground are removed. Deceleration therefore follows the crush load
// of whatever part is hitting (a soft wingtip, a stiff engine bay), and kinetic
// energy is absorbed as force times crushed distance instead of bouncing.
// Holding contacts are left to the rigid solver, with sliding wear on the skin.
class AircraftCrush
{
public:
    static constexpr float contactFriction = 0.45f;
    static constexpr float crushFriction = 0.55f;
    // Share of sliding friction work that abrades skin (the rest heats and gouges soil).
    static constexpr float wearFraction = 0.025f;
    // Faster terrain contacts are never resolved rigidly: they are crushing or about to be.
    // Jolt sees box edges a voxel center test can miss by half a voxel; delegating fast
    // contacts keeps a phantom rigid stop from ever beating the crush model.
    static constexpr float rigidClosingSpeedLimit = 2.5f;

    struct Step
    {
        bool contact = false;
        bool crushing = false; // Rigid terrain contact must be disabled for this step.
        glm::vec3 linearVelocity{0};
        glm::vec3 angularVelocity{0};
        std::vector<std::size_t> worn;
        std::optional<StaticImpact> impact;
    };

    explicit AircraftCrush(const Terrain& terrain) : terrain_(terrain) {}
    void rebuild(const AircraftStructure& structure);
    const StructuralVoxel& voxel(std::size_t index) const { return voxels_[index]; }
    // Excludes an already removed voxel until the next rebuild.
    void kill(std::size_t index) { voxels_[index].crushForce = 0; }
    // With rigidUnavailable (terrain collider older than the terrain), every contact is
    // resolved here and the step reports crushing so the rigid contact stays disabled.
    Step predict(const BodyState& body, const MassProperties& mass, float seconds, bool rigidUnavailable = false);
    // After a crushing step: voxels whose centers are now inside solid ground.
    std::vector<std::size_t> crushed(const BodyState& body);

private:
    float ceiling(float x, float z);
    // Highest possible ground under the body's bounds, or nullopt when it cannot touch.
    std::optional<float> groundBelow(const glm::vec3& position, float reach, float drop);

    const Terrain& terrain_;
    std::vector<StructuralVoxel> voxels_;
    float radius_ = 0;
    float wear_ = 0;
    std::unordered_map<std::uint64_t, float> ceilings_;
};
