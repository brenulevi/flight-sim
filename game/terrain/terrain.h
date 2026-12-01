#pragma once

#include <array>
#include <cstdint>
#include <map>
#include <shared_mutex>
#include <set>
#include <tuple>
#include <utility>
#include <vector>

#include <glm/vec3.hpp>

#include "rendering/colored_vertex.h"
#include "terrain_tile.h"

struct TerrainChunk
{
    ChunkCoord coord;
    int lod = 0;
    std::vector<ColoredVertex> vertices;
    std::vector<unsigned int> indices;
    glm::vec3 minimum;
    glm::vec3 maximum;
    std::uint64_t revision;
};

class Terrain
{
public:
    static constexpr int cellsPerChunk = 32;
    static constexpr int cellSize = 4;
    static constexpr int chunkSize = cellsPerChunk * cellSize;
    static constexpr float destructionVoxelSize = 0.5f;

    explicit Terrain(std::uint32_t seed);
    static ChunkCoord chunkAt(float x, float z);
    float heightAt(float x, float z) const;
    bool solidAt(const glm::vec3& point) const;
    // Upper bound of solid ground in the column containing (x, z); edits only remove material.
    float solidCeiling(float x, float z) const;
    std::vector<ChunkCoord> carveCrater(const glm::vec3& point, const glm::vec3& normal, const glm::vec3& velocity);
    std::uint64_t chunkRevision(ChunkCoord coord) const;
    TerrainChunk buildChunk(ChunkCoord coord) const;
    TerrainChunk buildTile(TerrainTile tile) const;
    std::uint64_t tileRevision(TerrainTile tile) const;
    static bool affectedBy(TerrainTile tile, ChunkCoord edited);

private:
    float height(int x, int z) const;
    float baseHeight(int x, int z) const;
    bool solid(const glm::vec3& point) const;
    float heightOffset(int x, int z) const;
    std::uint64_t revision(ChunkCoord coord) const;
    std::uint64_t revision(TerrainTile tile) const;
    std::pair<glm::vec3, glm::vec3> colors(int x, int z, float top, const std::array<float, 4>& neighbors) const;
    float noise(float x, float z, std::uint32_t salt) const;

    std::uint32_t seed_;
    mutable std::shared_mutex mutex_;
    std::uint64_t editSerial_ = 0;
    std::map<std::pair<int, int>, float> heightOffsets_;
    std::set<std::tuple<int,int,int>> removedVoxels_;
    // Only edited columns and their border are remeshed at destruction resolution.
    std::map<std::pair<int,int>, int> fineColumns_;
    std::map<ChunkCoord, std::uint64_t> revisions_;
};
