#pragma once

#include <compare>
#include <cstdint>
#include <map>
#include <shared_mutex>
#include <utility>
#include <vector>

#include <glm/vec3.hpp>

struct ChunkCoord
{
    int x;
    int z;
    auto operator<=>(const ChunkCoord&) const = default;
};

struct TerrainVertex
{
    glm::vec3 position;
    glm::vec3 normal;
    glm::vec3 color;
};

struct TerrainChunk
{
    ChunkCoord coord;
    std::vector<TerrainVertex> vertices;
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

    explicit Terrain(std::uint32_t seed);
    static ChunkCoord chunkAt(float x, float z);
    float heightAt(float x, float z) const;
    std::vector<ChunkCoord> carveCrater(const glm::vec3& point, const glm::vec3& normal, const glm::vec3& velocity);
    std::uint64_t chunkRevision(ChunkCoord coord) const;
    TerrainChunk buildChunk(ChunkCoord coord) const;

private:
    float height(int x, int z) const;
    float heightOffset(int x, int z) const;
    std::uint64_t revision(ChunkCoord coord) const;
    float noise(float x, float z, std::uint32_t salt) const;

    std::uint32_t seed_;
    mutable std::shared_mutex mutex_;
    std::map<std::pair<int, int>, float> heightOffsets_;
    std::map<ChunkCoord, std::uint64_t> revisions_;
};
