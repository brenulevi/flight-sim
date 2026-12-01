#pragma once

#include <set>
#include <vector>

#include "terrain_tile.h"

namespace TerrainLod
{
    constexpr int viewRadius = 64;
    constexpr int detailRadius = 8;
    constexpr int maxLevel = 4;

    struct Plan
    {
        std::set<TerrainTile> leaves;
        std::set<TerrainTile> nodes;
        std::vector<TerrainTile> roots;
    };

    int distance(TerrainTile tile, ChunkCoord center);
    Plan plan(ChunkCoord center);
    // Keep a resident parent until all four children cover its area. Old children can
    // also cover a newly coarsened leaf until its replacement is uploaded.
    std::vector<TerrainTile> select(const Plan& plan, const std::set<TerrainTile>& resident);
}
