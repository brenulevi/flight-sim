#pragma once

#include <algorithm>
#include <cmath>
#include <limits>
#include <optional>
#include <glm/common.hpp>
#include <glm/vec3.hpp>

struct VoxelHit
{
    float fraction = 0;
    glm::vec3 normal{0,1,0};
    glm::ivec3 cell{0};
};

// Visit every cell crossed by a segment, including thin faces at high speed.
// The callback receives integer cells; callers supply bounds and occupancy.
template<class Solid>
std::optional<VoxelHit> traceVoxelCells(glm::vec3 start, glm::vec3 end, float size, Solid solid)
{
    const auto delta = end - start;
    auto cell = glm::ivec3{glm::floor(start / size)};
    glm::ivec3 step{0};
    glm::vec3 next{std::numeric_limits<float>::infinity()}, stride = next;
    for (int axis = 0; axis < 3; ++axis)
    {
        if (std::abs(delta[axis]) < 1e-8f) continue;
        step[axis] = delta[axis] > 0 ? 1 : -1;
        next[axis] = ((cell[axis] + (step[axis] > 0 ? 1 : 0)) * size - start[axis]) / delta[axis];
        stride[axis] = size / std::abs(delta[axis]);
    }
    VoxelHit hit;
    while (true)
    {
        if (solid(cell))
        {
            hit.cell = cell;
            return hit;
        }
        const int axis = next.x <= next.y && next.x <= next.z ? 0 : (next.y <= next.z ? 1 : 2);
        if (next[axis] > 1) return std::nullopt;
        hit.fraction = std::max(0.0f, next[axis]);
        hit.normal = glm::vec3{0};
        hit.normal[axis] = -static_cast<float>(step[axis]);
        cell[axis] += step[axis];
        next[axis] += stride[axis];
    }
}
