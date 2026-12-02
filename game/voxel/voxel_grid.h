#pragma once

#include <cstdint>
#include <functional>
#include <span>
#include <vector>
#include <glm/vec3.hpp>

#include "physics/physics_world.h"
#include "rendering/colored_vertex.h"
#include "voxel_trace.h"

struct VoxelMesh
{
    std::vector<ColoredVertex> vertices;
    std::vector<unsigned int> indices;
};

// CPU-only local volume. Zero is air; other values index a material palette.
class VoxelGrid
{
public:
    VoxelGrid() = default;
    VoxelGrid(glm::vec3 origin, glm::ivec3 size, float cellSize);
    static VoxelGrid voxelize(const VoxelMesh& mesh, float cellSize,
                              std::span<const glm::vec3> palette);
    std::uint8_t get(glm::ivec3 cell) const;
    void set(glm::ivec3 cell, std::uint8_t material);
    glm::vec3 center(glm::ivec3 cell) const;
    glm::ivec3 size() const { return size_; }
    glm::vec3 origin() const { return origin_; }
    float cellSize() const { return cellSize_; }
    std::size_t count() const;
    void clear();
    glm::vec3 centroid() const;
    std::size_t cutSphere(glm::vec3 center, float radius);
    std::optional<VoxelHit> trace(glm::vec3 start, glm::vec3 end) const;
    // Groups without a structural attachment become separate, tightly bounded volumes.
    std::vector<VoxelGrid> detach(const std::function<bool(glm::vec3)>& attached);
    VoxelMesh mesh(std::span<const glm::vec3> palette, glm::vec3 offset = {},
                   const std::function<bool(glm::vec3)>& solidOutside = {}) const;
    std::vector<BoxCollider> boxes(float density, glm::vec3 offset = {}) const;
    // Each box takes the mean density (kg/m^3) of its voxels, indexed by material.
    std::vector<BoxCollider> boxes(std::span<const float, 256> densities, glm::vec3 offset = {}) const;

private:
    std::size_t index(glm::ivec3 cell) const;
    glm::vec3 origin_{0};
    glm::ivec3 size_{0};
    float cellSize_ = 0.1f;
    std::vector<std::uint8_t> cells_;
};
