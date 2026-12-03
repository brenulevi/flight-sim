#include "terrain.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <mutex>
#include <stdexcept>

#include "airfield.h"
#include "terrain_lod.h"
#include "frame_trace.h"
#include "voxel/voxel_grid.h"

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

Terrain::Terrain(std::uint32_t seed, bool recordEdits, bool withAirfield)
    : seed_(seed), recordEdits_(recordEdits), withAirfield_(withAirfield)
{
}

ChunkCoord Terrain::chunkAt(float x, float z)
{
    return {static_cast<int>(std::floor(x / chunkSize)), static_cast<int>(std::floor(z / chunkSize))};
}

float Terrain::heightAt(float x, float z) const
{
    std::shared_lock lock(mutex_);
    const float top=baseHeight(static_cast<int>(std::floor(x/cellSize)),static_cast<int>(std::floor(z/cellSize)));
    int y=static_cast<int>(std::round(top/destructionVoxelSize))-1;
    const int vx=static_cast<int>(std::floor(x/destructionVoxelSize));
    const int vz=static_cast<int>(std::floor(z/destructionVoxelSize));
    while (removedVoxels_.contains({vx,y,vz})) --y;
    return (y+1)*destructionVoxelSize;
}

bool Terrain::solid(const glm::vec3& point) const
{
    if (point.y>=baseHeight(static_cast<int>(std::floor(point.x/cellSize)),static_cast<int>(std::floor(point.z/cellSize)))) return false;
    const auto p=glm::ivec3{glm::floor(point/destructionVoxelSize)};
    return !removedVoxels_.contains({p.x,p.y,p.z});
}

float Terrain::solidCeiling(float x, float z) const
{
    // Base heights are immutable, so no lock is needed.
    return baseHeight(static_cast<int>(std::floor(x/cellSize)),static_cast<int>(std::floor(z/cellSize)));
}

bool Terrain::solidAt(const glm::vec3& point) const
{
    std::shared_lock lock(mutex_);
    return solid(point);
}

std::optional<VoxelHit> Terrain::trace(glm::vec3 start, glm::vec3 end) const
{
    std::shared_lock lock(mutex_);
    glm::ivec2 previous{std::numeric_limits<int>::max()};
    float top = 0;
    return traceVoxelCells(start, end, destructionVoxelSize, [&](glm::ivec3 cell) {
        const auto center = (glm::vec3{cell} + 0.5f) * destructionVoxelSize;
        const glm::ivec2 column{glm::floor(glm::vec2{center.x,center.z} / static_cast<float>(cellSize))};
        if (column != previous) { previous = column; top = baseHeight(column.x,column.y); }
        return center.y < top && !removedVoxels_.contains({cell.x,cell.y,cell.z});
    });
}

std::vector<ChunkCoord> Terrain::carveBullet(glm::vec3 point, glm::vec3 normal, float radius)
{
    if (radius <= 0) return {};
    return carve(point - normal * (destructionVoxelSize * 0.5f), {1,0,0}, radius, 1);
}

std::vector<ChunkCoord> Terrain::carveBlast(glm::vec3 point, glm::vec3 normal, float radius)
{
    if (radius <= 0) return {};
    return carve(point - normal * (0.2f * radius), {1, 0, 0}, radius, 1);
}

std::vector<ChunkCoord> Terrain::carveCrater(const glm::vec3& point, const glm::vec3& normal,
                                          const glm::vec3& velocity)
{
    const float speed=std::max(0.0f,-glm::dot(velocity,normal));
    if (speed<6) return {};
    const float radius=std::clamp(0.5f+speed*0.045f,0.75f,3.8f);
    const auto tangent=velocity+normal*speed;
    const float travel=glm::length(tangent);
    const auto along=travel>0.01f ? tangent/travel : glm::vec3{1,0,0};
    const float stretch=1.0f+0.65f*travel/std::max(glm::length(velocity),1.0f);
    const auto center=point-normal*(0.5f*destructionVoxelSize)+along*(radius*0.2f*(stretch-1));
    return carve(center,along,radius,stretch);
}

std::vector<ChunkCoord> Terrain::carve(glm::vec3 center, glm::vec3 along, float radius, float stretch)
{
    FrameTrace::Scope timing(FrameTrace::Crater);
    const auto low=glm::ivec3{glm::floor((center-glm::vec3{radius*stretch})/destructionVoxelSize)};
    const auto high=glm::ivec3{glm::floor((center+glm::vec3{radius*stretch})/destructionVoxelSize)};
    std::vector<TerrainRemoval> removals;
    for (int z=low.z; z<=high.z; ++z) for (int x=low.x; x<=high.x; ++x)
    {
        const int columnX=static_cast<int>(std::floor((x+0.5f)*destructionVoxelSize/cellSize));
        const int columnZ=static_cast<int>(std::floor((z+0.5f)*destructionVoxelSize/cellSize));
        const float top=baseHeight(columnX,columnZ);
        for (int y=low.y; y<=high.y; ++y)
        {
            const auto position=(glm::vec3{x,y,z}+0.5f)*destructionVoxelSize;
            if (position.y>=top) break;
            const auto delta=position-center;
            const float longitudinal=glm::dot(delta,along);
            const auto across=delta-along*longitudinal;
            if (glm::dot(across,across)+longitudinal*longitudinal/(stretch*stretch)>radius*radius) continue;
            if (!removals.empty() && removals.back().x == x && removals.back().z == z && removals.back().lastY + 1 == y)
                removals.back().lastY = y;
            else removals.push_back({x,z,y,y});
        }
    }
    return applyRemovals(removals);
}

std::vector<ChunkCoord> Terrain::applyRemovals(std::span<const TerrainRemoval> removals)
{
    std::vector<ChunkCoord> affected;
    std::set<std::pair<int,int>> touched;
    std::unique_lock lock(mutex_);
    for (const auto& [x,z,firstY,lastY] : removals)
    {
        int lowestRemoved = lastY + 1;
        for (int y = firstY; y <= lastY; ++y)
            if (removedVoxels_.emplace(x,y,z).second) lowestRemoved = std::min(lowestRemoved, y);
        if (lowestRemoved > lastY) continue;
        // Previously removed cells inside this run are already present in the edit stream.
        if (recordEdits_) recordedEdits_.push_back({x,z,lowestRemoved,lastY});

        const int columnX = static_cast<int>(std::floor((x+0.5f)*destructionVoxelSize/cellSize));
        const int columnZ = static_cast<int>(std::floor((z+0.5f)*destructionVoxelSize/cellSize));
        // Neighboring exposed faces can change across chunk edges.
        for (const auto offset : std::array<glm::ivec2,5>{{{0,0},{-1,0},{1,0},{0,-1},{0,1}}})
        {
            const auto key = std::pair{columnX+offset.x,columnZ+offset.y};
            const auto [it,inserted] = fineColumns_.try_emplace(key,lowestRemoved-1);
            if (!inserted) it->second = std::min(it->second,lowestRemoved-1);
            touched.insert(key);
        }
    }
    for (const auto& [x,z] : touched)
    {
        const float original=baseHeight(x,z);
        int y=static_cast<int>(std::round(original/destructionVoxelSize))-1;
        const int vx=static_cast<int>((x*cellSize+cellSize*0.5f)/destructionVoxelSize);
        const int vz=static_cast<int>((z*cellSize+cellSize*0.5f)/destructionVoxelSize);
        while (removedVoxels_.contains({vx,y,vz})) --y;
        heightOffsets_[{x,z}]=(y+1)*destructionVoxelSize-original;
        affected.push_back(chunkAt((x+0.5f)*cellSize,(z+0.5f)*cellSize));
    }
    std::ranges::sort(affected);
    const auto duplicates=std::ranges::unique(affected);
    affected.erase(duplicates.begin(),duplicates.end());
    if (!affected.empty()) ++editSerial_;
    for (const auto coord : affected) revisions_[coord]=editSerial_;
    return affected;
}

std::vector<ChunkCoord> Terrain::clearEdits()
{
    std::unique_lock lock(mutex_);
    std::vector<ChunkCoord> affected;
    if (removedVoxels_.empty()) return affected;
    ++editSerial_;
    for (auto& [chunk, revision] : revisions_)
    {
        affected.push_back(chunk);
        revision = editSerial_;
    }
    heightOffsets_.clear();
    fineColumns_.clear();
    removedVoxels_.clear();
    recordedEdits_.clear();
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
    return baseHeight(x,z)+heightOffset(x,z);
}

float Terrain::baseHeight(int x, int z) const
{
    const float worldX = static_cast<float>(x) * cellSize;
    const float worldZ = static_cast<float>(z) * cellSize;
    const float fieldX = worldX + cellSize * 0.5f - Airfield::centerX;
    const float fieldZ = worldZ + cellSize * 0.5f;
    const float fromField = std::max({0.0f, -fieldX - 52.0f, fieldX - 84.0f,
                                     Airfield::northEnd - 64.0f - fieldZ, fieldZ - Airfield::southEnd - 64.0f});
    if (withAirfield_ && fromField == 0.0f) return Airfield::elevation;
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
    const float graded = withAirfield_ && fromField < 144.0f
        ? std::lerp(Airfield::elevation, elevation, glm::smoothstep(0.0f, 144.0f, fromField)) : elevation;
    return step * std::floor(graded / step);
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
            heights[z][x] = baseHeight(firstX + x - 1, firstZ + z - 1);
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
            const auto [surface, side] = colors(worldX, worldZ, top, neighbors);
            if (const auto edited=fineColumns_.find({worldX,worldZ}); edited!=fineColumns_.end())
            {
                const float bottom=std::min(top-destructionVoxelSize,std::min(*std::ranges::min_element(neighbors),edited->second*destructionVoxelSize));
                const int firstY=static_cast<int>(std::floor(bottom/destructionVoxelSize));
                const int lastY=static_cast<int>(std::round(top/destructionVoxelSize));
                constexpr int resolution=static_cast<int>(cellSize/destructionVoxelSize);
                VoxelGrid grid({left,firstY*destructionVoxelSize,near},{resolution,lastY-firstY,resolution},destructionVoxelSize);
                for (int vz=0; vz<resolution; ++vz) for (int vy=0; vy<lastY-firstY; ++vy) for (int vx=0; vx<resolution; ++vx)
                {
                    const auto p=grid.center({vx,vy,vz});
                    const auto cell=glm::ivec3{glm::floor(p/destructionVoxelSize)};
                    if (!removedVoxels_.contains({cell.x,cell.y,cell.z})) grid.set({vx,vy,vz},vy==lastY-firstY-1 ? 1 : 2);
                }
                const std::array palette{glm::vec3{0},surface,side};
                // Cache neighbor base heights; only the sparse edit lookup varies per face.
                std::map<std::pair<int,int>,float> neighborHeights;
                for (int dz=-1; dz<=1; ++dz) for (int dx=-1; dx<=1; ++dx)
                    neighborHeights[{worldX+dx,worldZ+dz}]=baseHeight(worldX+dx,worldZ+dz);
                const auto mesh=grid.mesh(palette,{},[&](glm::vec3 p) {
                    const auto key=std::pair{static_cast<int>(std::floor(p.x/cellSize)),static_cast<int>(std::floor(p.z/cellSize))};
                    if (p.y>=neighborHeights.at(key)) return false;
                    const auto c=glm::ivec3{glm::floor(p/destructionVoxelSize)};
                    return !removedVoxels_.contains({c.x,c.y,c.z});
                });
                const auto first=static_cast<unsigned int>(chunk.vertices.size());
                chunk.vertices.insert(chunk.vertices.end(),mesh.vertices.begin(),mesh.vertices.end());
                for (const auto index : mesh.indices) chunk.indices.push_back(first+index);
                chunk.minimum.y=std::min(chunk.minimum.y,bottom);
                chunk.maximum.y=std::max(chunk.maximum.y,top);
                continue;
            }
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

std::pair<glm::vec3, glm::vec3> Terrain::colors(int x, int z, float top, const std::array<float, 4>& neighbors) const
{
    if (withAirfield_ && Airfield::paved((x + 0.5f) * cellSize, (z + 0.5f) * cellSize))
        return {{0.22f, 0.23f, 0.24f}, {0.29f, 0.22f, 0.16f}};

    const float moisture = noise(x / 57.0f, z / 57.0f, 0xd2u);
    const float shade = std::lerp(0.93f, 1.07f, noise(x / 2.7f, z / 2.7f, 0xe5u));
    const glm::vec3 grass = glm::mix(glm::vec3{0.48f, 0.52f, 0.25f}, glm::vec3{0.20f, 0.39f, 0.20f}, moisture);
    const auto [low, high] = std::ranges::minmax(neighbors);
    const float slope = glm::smoothstep(3.0f, 13.0f, std::max(top - low, high - top));
    const float stone = std::max(glm::smoothstep(250.0f, 545.0f, top),
                 glm::smoothstep(150.0f, 315.0f, top) * slope);
    const float snowLine = std::lerp(525.0f, 650.0f, moisture);
    const float snow = glm::smoothstep(snowLine, snowLine + 120.0f, top) * std::lerp(1.0f, 0.55f, slope);
    constexpr glm::vec3 rock{0.49f, 0.47f, 0.43f};
    const float displacement = heightOffset(x, z);
    const auto soil = glm::mix(glm::vec3{0.37f, 0.28f, 0.18f}, glm::vec3{0.24f, 0.16f, 0.09f},
               glm::smoothstep(0.0f, 7.0f, -displacement));
    const auto undisturbed = glm::mix(glm::mix(grass, rock, stone), glm::vec3{0.88f, 0.91f, 0.93f}, snow);
    const auto surface = glm::mix(undisturbed, soil, glm::smoothstep(0.0f, 0.8f, std::abs(displacement))) * shade;
    const auto side = glm::mix(glm::mix(glm::vec3{0.34f, 0.27f, 0.18f}, rock, stone), surface, 0.35f);
    return {surface, side};
}

bool Terrain::affectedBy(TerrainTile tile, ChunkCoord edited)
{
    if (tile.level == 0) return tile.origin == edited;
    // Coarse vertices include the far edge and central-difference normal samples.
    const int padding = 1 + tile.sampleStep() / cellsPerChunk;
    return edited.x >= tile.origin.x - padding && edited.x <= tile.origin.x + tile.span() + padding &&
           edited.z >= tile.origin.z - padding && edited.z <= tile.origin.z + tile.span() + padding;
}

std::uint64_t Terrain::revision(TerrainTile tile) const
{
    if (tile.level == 0) return revision(tile.origin);
    std::uint64_t latest = 0;
    for (const auto& [coord, serial] : revisions_)
        if (affectedBy(tile, coord)) latest = std::max(latest, serial);
    return latest;
}

std::uint64_t Terrain::tileRevision(TerrainTile tile) const
{
    std::shared_lock lock(mutex_);
    return revision(tile);
}

TerrainChunk Terrain::buildTile(TerrainTile tile) const
{
    if (tile.level < 0 || tile.level > TerrainLod::maxLevel) throw std::invalid_argument("Invalid terrain LOD");
    if (tile.origin.x % tile.span() || tile.origin.z % tile.span()) throw std::invalid_argument("Unaligned terrain tile");
    if (tile.level == 0) return buildChunk(tile.origin);
    std::shared_lock lock(mutex_);
    TerrainChunk chunk{};
    chunk.coord = tile.origin;
    chunk.lod = tile.level;
    chunk.revision = revision(tile);
    const int step = tile.sampleStep();
    const int cells = cellsPerChunk * tile.span() / step;
    const int firstX = tile.origin.x * cellsPerChunk;
    const int firstZ = tile.origin.z * cellsPerChunk;
    const float columnSize = static_cast<float>(step * cellSize);
    chunk.minimum = {firstX * cellSize, std::numeric_limits<float>::max(), firstZ * cellSize};
    chunk.maximum = {chunk.minimum.x + tile.span() * chunkSize, std::numeric_limits<float>::lowest(),
                     chunk.minimum.z + tile.span() * chunkSize};
    chunk.vertices.reserve(cells * cells * 12);
    chunk.indices.reserve(cells * cells * 18);

    // Each coarse sample represents a solid column, just like full-detail terrain.
    // Keep horizontal tops and vertical sides instead of interpolating height ramps.
    const int haloWidth = cells + 2;
    std::vector<float> heights(haloWidth * haloWidth);
    for (int z = -1; z <= cells; ++z)
        for (int x = -1; x <= cells; ++x)
            heights[(z + 1) * haloWidth + x + 1] = height(firstX + x * step + step / 2,
                                                         firstZ + z * step + step / 2);
    const auto sample = [&](int x, int z) { return heights[(z + 1) * haloWidth + x + 1]; };
    for (int z = 0; z < cells; ++z)
        for (int x = 0; x < cells; ++x)
        {
            chunk.minimum.y = std::min(chunk.minimum.y, sample(x,z));
            chunk.maximum.y = std::max(chunk.maximum.y, sample(x,z));
        }
    // Boundary walls extend below the surface to cover differences between LODs.
    // They replace ordinary boundary faces, avoiding coplanar faces over the skirt.
    const float skirtBottom = std::min(-128.0f, chunk.minimum.y - 128.0f);
    constexpr std::array<glm::vec3, 4> normals{{{-1, 0, 0}, {0, 0, 1}, {1, 0, 0}, {0, 0, -1}}};
    for (int z = 0; z < cells; ++z)
    {
        for (int x = 0; x < cells; ++x)
        {
            const int worldX = firstX + x * step + step / 2;
            const int worldZ = firstZ + z * step + step / 2;
            const float left = static_cast<float>(firstX + x * step) * cellSize;
            const float near = static_cast<float>(firstZ + z * step) * cellSize;
            const float top = sample(x,z);
            const std::array<float,4> neighbors{sample(x-1,z), sample(x,z+1), sample(x+1,z), sample(x,z-1)};
            const std::array<bool,4> boundary{x == 0, z == cells-1, x == cells-1, z == 0};
            const std::array<glm::vec3,4> corners{{{left,top,near}, {left,top,near+columnSize},
                                                  {left+columnSize,top,near+columnSize}, {left+columnSize,top,near}}};
            // Palette slopes use the original cells so reducing geometry does not
            // make distant grass turn into rock. Every face has a flat normal/color.
            const auto [surface, side] = colors(worldX, worldZ, top,
                {height(worldX-1,worldZ), height(worldX,worldZ+1), height(worldX+1,worldZ), height(worldX,worldZ-1)});
            addQuad(chunk, corners[0], corners[1], corners[2], corners[3], {0,1,0}, surface);
            for (std::size_t edge = 0; edge < corners.size(); ++edge)
            {
                const float bottom = boundary[edge] ? skirtBottom : neighbors[edge];
                if (bottom >= top) continue;
                const auto a = corners[edge], b = corners[(edge+1) % corners.size()];
                addQuad(chunk, {a.x,bottom,a.z}, {b.x,bottom,b.z}, b, a, normals[edge], side);
            }
        }
    }
    chunk.minimum.y = skirtBottom;
    return chunk;
}
