#include "terrain_streamer.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <span>

#include <glm/geometric.hpp>
#include <glm/gtc/matrix_access.hpp>

#include "rendering/renderer.h"
#include "rendering/vertex_buffer_layout.h"

namespace
{
    constexpr int keepRadius = TerrainStreamer::viewRadius + 1;
    constexpr std::size_t readyCapacity = 8;
    constexpr int uploadsPerFrame = 3;

    bool within(ChunkCoord coord, ChunkCoord center, int radius)
    {
        return std::abs(coord.x - center.x) <= radius && std::abs(coord.z - center.z) <= radius;
    }

    int distanceSquared(ChunkCoord coord, ChunkCoord center)
    {
        const int x = coord.x - center.x;
        const int z = coord.z - center.z;
        return x * x + z * z;
    }

    bool intersectsFrustum(const std::array<glm::vec4, 6>& planes,
                           const glm::vec3& minimum, const glm::vec3& maximum)
    {
        for (const auto& plane : planes)
        {
            const glm::vec3 corner{plane.x >= 0 ? maximum.x : minimum.x,
                                   plane.y >= 0 ? maximum.y : minimum.y,
                                   plane.z >= 0 ? maximum.z : minimum.z};
            if (glm::dot(plane, glm::vec4(corner, 1.0f)) < 0.0f)
            {
                return false;
            }
        }
        return true;
    }
}

TerrainStreamer::UploadedChunk::UploadedChunk(const TerrainChunk& data)
    : mesh(std::as_bytes(std::span(data.vertices)), data.indices, VertexBufferLayout(sizeof(TerrainVertex), {
          {0, 3, GL_FLOAT, GL_FALSE, offsetof(TerrainVertex, position)},
          {1, 3, GL_FLOAT, GL_FALSE, offsetof(TerrainVertex, normal)},
          {2, 3, GL_FLOAT, GL_FALSE, offsetof(TerrainVertex, color)},
      })), minimum(data.minimum), maximum(data.maximum)
{
}

TerrainStreamer::TerrainStreamer(const Terrain& terrain)
    : terrain_(terrain), worker_([this](std::stop_token stop) { buildChunks(stop); })
{
}

void TerrainStreamer::moveCenter(ChunkCoord center)
{
    std::erase_if(loaded_, [center](const auto& entry) { return !within(entry.first, center, keepRadius); });

    {
        std::lock_guard lock(mutex_);
        center_ = center;
        std::erase_if(ready_, [center](const auto& chunk) { return !within(chunk.coord, center, viewRadius); });
        requests_.clear();
        for (int z = -viewRadius; z <= viewRadius; ++z)
        {
            for (int x = -viewRadius; x <= viewRadius; ++x)
            {
                const ChunkCoord coord{center.x + x, center.z + z};
                if (loaded_.contains(coord) || building_ == coord ||
                    std::ranges::any_of(ready_, [coord](const auto& chunk) { return chunk.coord == coord; }))
                {
                    continue;
                }
                requests_.push_back(coord);
            }
        }
        std::ranges::sort(requests_, [center](ChunkCoord a, ChunkCoord b) {
            return distanceSquared(a, center) < distanceSquared(b, center);
        });
    }
    changed_.notify_one();
}

void TerrainStreamer::buildChunks(std::stop_token stop)
{
    try
    {
        std::unique_lock lock(mutex_);
        while (changed_.wait(lock, stop, [this] { return !requests_.empty() && ready_.size() < readyCapacity; }) &&
               !stop.stop_requested())
        {
            const ChunkCoord coord = requests_.front();
            requests_.pop_front();
            building_ = coord;
            lock.unlock();
            auto chunk = terrain_.buildChunk(coord);
            lock.lock();
            building_.reset();
            if (within(coord, *center_, viewRadius))
            {
                ready_.push_back(std::move(chunk));
            }
        }
    }
    catch (...)
    {
        std::lock_guard lock(mutex_);
        workerError_ = std::current_exception();
    }
}

bool TerrainStreamer::update(ChunkCoord center)
{
    // Only the render thread changes center_ and owns the uploaded meshes.
    const bool centerMoved = center_ != center;
    if (centerMoved)
    {
        moveCenter(center);
    }

    std::array<std::optional<TerrainChunk>, uploadsPerFrame> batch;
    {
        std::lock_guard lock(mutex_);
        if (workerError_)
        {
            std::rethrow_exception(workerError_);
        }
        for (auto& chunk : batch)
        {
            if (ready_.empty())
            {
                break;
            }
            chunk.emplace(std::move(ready_.front()));
            ready_.pop_front();
        }
    }
    changed_.notify_one();

    bool terrainChanged = centerMoved;
    for (const auto& chunk : batch)
    {
        if (chunk)
        {
            if (chunk->revision == terrain_.chunkRevision(chunk->coord))
            {
                loaded_.try_emplace(chunk->coord, *chunk);
            }
            else
            {
                loaded_.try_emplace(chunk->coord, terrain_.buildChunk(chunk->coord));
            }
            terrainChanged = true;
        }
    }
    return terrainChanged;
}

void TerrainStreamer::refresh(std::span<const ChunkCoord> affected)
{
    for (const auto coord : affected)
    {
        if (auto entry = loaded_.find(coord); entry != loaded_.end())
        {
            const auto chunk = terrain_.buildChunk(coord);
            loaded_.erase(entry);
            loaded_.try_emplace(coord, chunk);
        }
    }
}

void TerrainStreamer::drawVisible(const Renderer& renderer, const glm::mat4& viewProjection) const
{
    const auto x = glm::row(viewProjection, 0);
    const auto y = glm::row(viewProjection, 1);
    const auto z = glm::row(viewProjection, 2);
    const auto w = glm::row(viewProjection, 3);
    const std::array planes{w + x, w - x, w + y, w - y, w + z, w - z};
    for (const auto& [coord, chunk] : loaded_)
    {
        if (within(coord, *center_, viewRadius) && intersectsFrustum(planes, chunk.minimum, chunk.maximum))
        {
            renderer.draw(chunk.mesh);
        }
    }
}

