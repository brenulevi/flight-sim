#pragma once

#include <array>
#include <memory>
#include <span>
#include <unordered_map>
#include "flight/aircraft_structure.h"
#include "particles/particle_system.h"

class Terrain;

// Individual visual voxels share one instanced draw and a bounded CPU pool.
// They never enter the rigid-body solver or terrain collision streaming.
class AircraftDebris
{
public:
    static constexpr std::size_t capacity = 65536;
    AircraftDebris();
    void emit(std::span<const AircraftVoxel> voxels, const BodyState& body,
              const StaticImpact& impact, const std::array<glm::quat,7>& rotations,
              const std::array<glm::vec3,7>& pivots = AirplaneMesh::partOrigins);
    void step(float seconds, const Terrain& terrain);
    void clear();
    std::shared_ptr<ParticleSystem> system() const { return system_; }

private:
    std::shared_ptr<ParticleSystem> system_;
    std::unordered_map<std::uint64_t,float> heights_;
};
