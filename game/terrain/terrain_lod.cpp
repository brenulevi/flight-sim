#include "terrain_lod.h"

#include <algorithm>

int TerrainLod::distance(TerrainTile tile, ChunkCoord center)
{
    return std::max({tile.origin.x - center.x, center.x - (tile.origin.x + tile.span() - 1),
                     tile.origin.z - center.z, center.z - (tile.origin.z + tile.span() - 1), 0});
}

TerrainLod::Plan TerrainLod::plan(ChunkCoord center)
{
    Plan result;
    const auto visit = [&](auto&& self, TerrainTile tile) -> void {
        result.nodes.insert(tile);
        if (tile.level > 0 && distance(tile, center) <= detailRadius * tile.level)
        {
            for (const auto child : terrainChildren(tile)) self(self, child);
        }
        else result.leaves.insert(tile);
    };
    constexpr int rootSpan = 1 << maxLevel;
    const int firstX = terrainFloorDiv(center.x - viewRadius, rootSpan) * rootSpan;
    const int firstZ = terrainFloorDiv(center.z - viewRadius, rootSpan) * rootSpan;
    for (int z = firstZ; z <= center.z + viewRadius; z += rootSpan)
    {
        for (int x = firstX; x <= center.x + viewRadius; x += rootSpan)
        {
            const TerrainTile root{{x, z}, maxLevel};
            result.roots.push_back(root);
            visit(visit, root);
        }
    }
    return result;
}

std::vector<TerrainTile> TerrainLod::select(const Plan& plan, const std::set<TerrainTile>& resident)
{
    // Prune empty subtrees when a new part of the horizon has not loaded yet.
    std::set<TerrainTile> available;
    for (auto tile : resident)
    {
        available.insert(tile);
        while (tile.level < maxLevel) { tile = terrainParent(tile); available.insert(tile); }
    }
    struct Coverage { bool complete = false; std::vector<TerrainTile> tiles; };
    const auto visit = [&](auto&& self, TerrainTile tile) -> Coverage {
        if (!available.contains(tile)) return {};
        const bool loaded = resident.contains(tile);
        if (loaded && (plan.leaves.contains(tile) || !plan.nodes.contains(tile))) return {true, {tile}};
        Coverage result{tile.level > 0, {}};
        if (tile.level > 0)
        {
            for (const auto child : terrainChildren(tile))
            {
                auto coverage = self(self, child);
                result.complete &= coverage.complete;
                result.tiles.insert(result.tiles.end(), coverage.tiles.begin(), coverage.tiles.end());
            }
        }
        if (!result.complete && loaded) return {true, {tile}};
        return result;
    };
    std::vector<TerrainTile> result;
    for (const auto root : plan.roots)
    {
        const auto coverage = visit(visit, root);
        result.insert(result.end(), coverage.tiles.begin(), coverage.tiles.end());
    }
    return result;
}
