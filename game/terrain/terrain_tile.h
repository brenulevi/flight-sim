#pragma once

#include <array>
#include <compare>

struct ChunkCoord
{
    int x;
    int z;
    auto operator<=>(const ChunkCoord&) const = default;
};

// Origins and spans use full-resolution chunk coordinates, including at negative positions.
struct TerrainTile
{
    ChunkCoord origin;
    int level = 0;
    int span() const { return 1 << level; }
    int sampleStep() const { return 1 << level; }
    auto operator<=>(const TerrainTile&) const = default;
};

inline int terrainFloorDiv(int value, int divisor)
{
    return value / divisor - (value % divisor < 0 ? 1 : 0);
}

inline TerrainTile terrainParent(TerrainTile tile)
{
    const int span = tile.span() * 2;
    return {{terrainFloorDiv(tile.origin.x, span) * span, terrainFloorDiv(tile.origin.z, span) * span}, tile.level + 1};
}

inline std::array<TerrainTile, 4> terrainChildren(TerrainTile tile)
{
    const int half = tile.span() / 2;
    return {{{tile.origin, tile.level - 1}, {{tile.origin.x + half, tile.origin.z}, tile.level - 1},
             {{tile.origin.x, tile.origin.z + half}, tile.level - 1},
             {{tile.origin.x + half, tile.origin.z + half}, tile.level - 1}}};
}
