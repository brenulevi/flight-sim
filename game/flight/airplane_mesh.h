#pragma once

#include <array>
#include <memory>

#include <glm/mat4x4.hpp>

#include "aircraft_layout.h"
#include "rendering/mesh.h"
#include "voxel/voxel_grid.h"

class AirplaneMesh
{
public:
    AirplaneMesh();
    std::shared_ptr<const Mesh> airframe() const;
    std::shared_ptr<const Mesh> wing(std::size_t index) const;
    std::shared_ptr<const Mesh> surface(std::size_t index) const;
    static constexpr std::array wingCenters{glm::vec3{-2.5f, -0.125f, -0.26f},
                                            glm::vec3{2.5f, -0.125f, -0.26f}};
    static constexpr float wingHinge = 0.21f;
    static constexpr float tailHinge = 3.20f;
    static constexpr float finHinge = 3.43f;
    static constexpr float voxelSize = 0.1f;
    static constexpr std::array palette{glm::vec3{0}, glm::vec3{0.94f,0.88f,0.71f},
        glm::vec3{0.92f,0.20f,0.12f}, glm::vec3{0.14f,0.21f,0.24f}, glm::vec3{0.21f,0.48f,0.61f}};
    // Airframe, wings, ailerons, elevator, rudder. All voxel coordinates are aircraft-local.
    static constexpr std::array partOrigins{glm::vec3{0}, wingCenters[0], wingCenters[1],
        glm::vec3{0,-0.125f,wingHinge}, glm::vec3{0,-0.125f,wingHinge},
        glm::vec3{0,0.15f,tailHinge}, glm::vec3{0,0,finHinge}};
    static std::array<VoxelGrid, 7> voxelParts();
    static std::shared_ptr<const Mesh> uploadVoxels(const VoxelGrid& grid, glm::vec3 offset = {});
    static std::shared_ptr<const Mesh> landingGear(std::size_t wheel, bool relocated = false);
    static std::shared_ptr<const Mesh> engine(EngineKind kind);
    static Transform engineTransform(glm::vec3 mount, glm::vec3 mountNormal);

private:
    std::shared_ptr<const Mesh> airframe_;
    std::array<std::shared_ptr<const Mesh>, 2> wings_;
    std::array<std::shared_ptr<const Mesh>, 4> surfaces_;
};
