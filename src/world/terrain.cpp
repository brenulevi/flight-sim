#include "terrain.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <mutex>

#include <glm/common.hpp>
#include <glm/geometric.hpp>
#include <glm/vec2.hpp>

namespace
{
    std::uint32_t mixBits(std::uint32_t value)
    {
        value ^= value >> 16;
        value *= 0x7feb352du;
        value ^= value >> 15;
        value *= 0x846ca68bu;
        return value ^ (value >> 16);
    }

    void addQuad(TerrainChunk& chunk, glm::vec3 a, glm::vec3 b, glm::vec3 c, glm::vec3 d,
                 const glm::vec3& normal, const glm::vec3& color)
    {
        const auto first = static_cast<unsigned int>(chunk.vertices.size());
        chunk.vertices.insert(chunk.vertices.end(), {{a, normal, color}, {b, normal, color},
                                                     {c, normal, color}, {d, normal, color}});
        chunk.indices.insert(chunk.indices.end(), {first, first + 1, first + 2, first, first + 2, first + 3});
    }
}

Terrain::Terrain(std::uint32_t seed) : seed_(seed)
{
}

ChunkCoord Terrain::chunkAt(float x, float z)
{
    return {static_cast<int>(std::floor(x / chunkSize)), static_cast<int>(std::floor(z / chunkSize))};
}

float Terrain::heightAt(float x, float z) const
{
    std::shared_lock lock(mutex_);
    return height(static_cast<int>(std::floor(x / cellSize)), static_cast<int>(std::floor(z / cellSize)));
}

std::vector<ChunkCoord> Terrain::carveCrater(const glm::vec3& point, const glm::vec3& normal,
                                          const glm::vec3& velocity)
{
    const float closingSpeed = std::max(0.0f, -glm::dot(velocity, normal));
    const auto tangent = velocity + normal * closingSpeed;
    const glm::vec2 groundTravel{tangent.x, tangent.z};
    const float travelSpeed = glm::length(groundTravel);
    const auto forward = travelSpeed > 0.01f ? groundTravel / travelSpeed : glm::vec2{1, 0};
    const auto across = glm::vec2{-forward.y, forward.x};
    const float obliqueness = travelSpeed / std::max(1.0f, std::hypot(closingSpeed, travelSpeed));
    // The airplane's mass is fixed. Squared normal speed scales the excavating energy.
    const float speedRatio = closingSpeed / 42.0f;
    const float strength = -std::expm1(-speedRatio * speedRatio);
    const float halfWidth = std::lerp(7.5f, 14.0f, strength);
    const float halfLength = halfWidth * (1.0f + 1.35f * obliqueness);
    const float depth = std::lerp(1.8f, 8.0f, strength);
    // Move a side impact into the struck column rather than centering it in open air.
    const auto contact = point - normal * (0.5f * cellSize);
    const auto center = glm::vec2{contact.x, contact.z} + forward * (0.27f * halfLength * obliqueness);
    const auto extent = (glm::abs(forward) * halfLength + glm::abs(across) * halfWidth) * 1.32f;
    const int firstX = static_cast<int>(std::floor((center.x - extent.x) / cellSize));
    const int lastX = static_cast<int>(std::floor((center.x + extent.x) / cellSize));
    const int firstZ = static_cast<int>(std::floor((center.y - extent.y) / cellSize));
    const int lastZ = static_cast<int>(std::floor((center.y + extent.y) / cellSize));
    std::vector<ChunkCoord> affected;
    std::unique_lock lock(mutex_);
    for (int z = firstZ; z <= lastZ; ++z)
    {
        for (int x = firstX; x <= lastX; ++x)
        {
            const auto delta = glm::vec2{(x + 0.5f) * cellSize, (z + 0.5f) * cellSize} - center;
            const float along = glm::dot(delta, forward) / halfLength;
            const float side = glm::dot(delta, across) / halfWidth;
            const float radius = std::hypot(along, side) /
                                 std::lerp(0.94f, 1.06f, noise(x * 0.45f, z * 0.45f, 0x9bu));
            const float bowl = std::max(0.0f, 1.0f - radius * radius);
            const float rim = 1.0f - glm::smoothstep(0.0f, 0.17f, std::abs(radius - 1.06f));
            const float deposited = depth * 0.21f * rim * (1.0f + 0.65f * obliqueness * std::clamp(along, -1.0f, 1.0f));
            const float offset = std::round((deposited - depth * bowl * bowl) * 4.0f) * 0.25f;
            if (offset == 0.0f)
            {
                continue;
            }
            heightOffsets_[{x, z}] += offset;
            // The exposed sides of adjacent columns depend on this column's height.
            for (const auto& [offsetX, offsetZ] : std::array<std::pair<int, int>, 5>{
                     {{0, 0}, {-1, 0}, {1, 0}, {0, -1}, {0, 1}}})
            {
                affected.push_back(chunkAt((x + offsetX + 0.5f) * cellSize, (z + offsetZ + 0.5f) * cellSize));
            }
        }
    }
    std::ranges::sort(affected);
    const auto duplicates = std::ranges::unique(affected);
    affected.erase(duplicates.begin(), duplicates.end());
    for (const auto coord : affected)
    {
        ++revisions_[coord];
    }
    return affected;
}

std::uint64_t Terrain::chunkRevision(ChunkCoord coord) const
{
    std::shared_lock lock(mutex_);
    return revision(coord);
}

std::uint64_t Terrain::revision(ChunkCoord coord) const
{
    const auto entry = revisions_.find(coord);
    return entry == revisions_.end() ? 0 : entry->second;
}

float Terrain::heightOffset(int x, int z) const
{
    const auto entry = heightOffsets_.find({x, z});
    return entry == heightOffsets_.end() ? 0.0f : entry->second;
}

float Terrain::noise(float x, float z, std::uint32_t salt) const
{
    const int ix = static_cast<int>(std::floor(x));
    const int iz = static_cast<int>(std::floor(z));
    const auto sample = [seed = seed_ ^ salt](int sx, int sz) {
        const auto hash = mixBits(seed ^ mixBits(static_cast<std::uint32_t>(sx) * 0x9e3779b9u) ^
                                  mixBits(static_cast<std::uint32_t>(sz) * 0x85ebca6bu));
        return static_cast<float>(hash >> 8) / 16777215.0f;
    };
    const float tx = glm::smoothstep(0.0f, 1.0f, x - ix);
    const float tz = glm::smoothstep(0.0f, 1.0f, z - iz);
    return std::lerp(std::lerp(sample(ix, iz), sample(ix + 1, iz), tx),
                     std::lerp(sample(ix, iz + 1), sample(ix + 1, iz + 1), tx), tz);
}

float Terrain::height(int x, int z) const
{
    const float worldX = static_cast<float>(x) * cellSize;
    const float worldZ = static_cast<float>(z) * cellSize;
    const float along = 0.48f * worldX + 0.877f * worldZ;
    const float across = 0.877f * worldX - 0.48f * worldZ;

    // Continuous valleys bend between the ranges. Cross valleys open passes through the ridges.
    const float bend = 160.0f * std::sin(along / 520.0f) +
                       180.0f * (noise(along / 680.0f, 0.0f, 0x32u) - 0.5f);
    const float valleyDistance = std::abs(std::remainder(across - bend, 1540.0f));
    const float valleyWidth = std::lerp(110.0f, 180.0f, noise(along / 880.0f, across / 1540.0f, 0x61u));
    const float valleyWall = glm::smoothstep(valleyWidth, 650.0f, valleyDistance);
    const float passBend = 190.0f * (noise(across / 720.0f, 0.0f, 0x94u) - 0.5f);
    const float passDistance = std::abs(std::remainder(along + across * 0.30f + passBend + 660.0f, 2350.0f));
    const float range = valleyWall * std::lerp(0.13f, 1.0f, glm::smoothstep(70.0f, 330.0f, passDistance));

    const float foothills = 30.0f * noise(worldX / 680.0f, worldZ / 680.0f, 0xb7u) +
                            8.0f * noise(worldX / 145.0f, worldZ / 145.0f, 0x6fu);
    const float warp = 165.0f * (noise(worldX / 475.0f, worldZ / 475.0f, 0xa1u) - 0.5f);
    const float ridge = 1.0f - std::abs(2.0f * noise((along + warp) / 510.0f, (across - warp) / 435.0f, 0x72u) - 1.0f);
    const float massif = noise(worldX / 890.0f, worldZ / 890.0f, 0xfeu);
    const float detail = 28.0f * noise(worldX / 105.0f, worldZ / 105.0f, 0x83u) +
                         8.0f * noise(worldX / 42.0f, worldZ / 42.0f, 0x53u);
    const float elevation = 28.0f + foothills + range * (110.0f + 280.0f * massif + 360.0f * ridge * ridge + detail);
    constexpr float step = 2.0f;
    return step * std::floor(elevation / step) + heightOffset(x, z);
}

TerrainChunk Terrain::buildChunk(ChunkCoord coord) const
{
    std::shared_lock lock(mutex_);
    constexpr int size = cellsPerChunk + 2;
    const int firstX = coord.x * cellsPerChunk;
    const int firstZ = coord.z * cellsPerChunk;
    std::array<std::array<float, size>, size> heights;
    for (int z = 0; z < size; ++z)
    {
        for (int x = 0; x < size; ++x)
        {
            heights[z][x] = height(firstX + x - 1, firstZ + z - 1);
        }
    }

    TerrainChunk chunk{};
    chunk.coord = coord;
    chunk.revision = revision(coord);
    chunk.minimum = {static_cast<float>(firstX) * cellSize, std::numeric_limits<float>::max(),
                     static_cast<float>(firstZ) * cellSize};
    chunk.maximum = chunk.minimum + glm::vec3{chunkSize, 0, chunkSize};
    chunk.maximum.y = std::numeric_limits<float>::lowest();
    chunk.vertices.reserve(cellsPerChunk * cellsPerChunk * 6);
    chunk.indices.reserve(cellsPerChunk * cellsPerChunk * 9);

    constexpr std::array<glm::vec3, 4> normals{{{-1, 0, 0}, {0, 0, 1}, {1, 0, 0}, {0, 0, -1}}};
    for (int z = 1; z <= cellsPerChunk; ++z)
    {
        for (int x = 1; x <= cellsPerChunk; ++x)
        {
            const int worldX = firstX + x - 1;
            const int worldZ = firstZ + z - 1;
            const float left = static_cast<float>(worldX) * cellSize;
            const float near = static_cast<float>(worldZ) * cellSize;
            const float top = heights[z][x];
            const std::array<float, 4> neighbors{heights[z][x - 1], heights[z + 1][x],
                                                 heights[z][x + 1], heights[z - 1][x]};
            const std::array<glm::vec3, 4> corners{{{left, top, near}, {left, top, near + cellSize},
                                                   {left + cellSize, top, near + cellSize},
                                                   {left + cellSize, top, near}}};
            const float moisture = noise(worldX / 57.0f, worldZ / 57.0f, 0xd2u);
            const float shade = std::lerp(0.93f, 1.07f, noise(worldX / 2.7f, worldZ / 2.7f, 0xe5u));
            const glm::vec3 grass = glm::mix(glm::vec3{0.48f, 0.52f, 0.25f}, glm::vec3{0.20f, 0.39f, 0.20f}, moisture);
            const auto [low, high] = std::ranges::minmax(neighbors);
            const float slope = glm::smoothstep(3.0f, 13.0f, std::max(top - low, high - top));
            const float stone = std::max(glm::smoothstep(250.0f, 545.0f, top),
                                         glm::smoothstep(150.0f, 315.0f, top) * slope);
            const float snowLine = std::lerp(525.0f, 650.0f, moisture);
            const float snow = glm::smoothstep(snowLine, snowLine + 120.0f, top) * std::lerp(1.0f, 0.55f, slope);
            constexpr glm::vec3 rock{0.49f, 0.47f, 0.43f};
            const float displacement = heightOffset(worldX, worldZ);
            const auto soil = glm::mix(glm::vec3{0.37f, 0.28f, 0.18f}, glm::vec3{0.24f, 0.16f, 0.09f},
                                       glm::smoothstep(0.0f, 7.0f, -displacement));
            const auto undisturbed = glm::mix(glm::mix(grass, rock, stone), glm::vec3{0.88f, 0.91f, 0.93f}, snow);
            const auto surface = glm::mix(undisturbed, soil, glm::smoothstep(0.0f, 0.8f, std::abs(displacement))) * shade;
            const auto side = glm::mix(glm::mix(glm::vec3{0.34f, 0.27f, 0.18f}, rock, stone), surface, 0.35f);
            addQuad(chunk, corners[0], corners[1], corners[2], corners[3], {0, 1, 0}, surface);
            chunk.minimum.y = std::min(chunk.minimum.y, top);
            chunk.maximum.y = std::max(chunk.maximum.y, top);

            for (std::size_t edge = 0; edge < corners.size(); ++edge)
            {
                if (neighbors[edge] < top)
                {
                    const glm::vec3 a = corners[edge];
                    const glm::vec3 b = corners[(edge + 1) % corners.size()];
                    const float bottom = neighbors[edge];
                    addQuad(chunk, {a.x, bottom, a.z}, {b.x, bottom, b.z}, b, a, normals[edge], side);
                    chunk.minimum.y = std::min(chunk.minimum.y, bottom);
                }
            }
        }
    }
    return chunk;
}
