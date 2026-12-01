#include "terrain_collision.h"

#include <algorithm>
#include <optional>
#include <utility>
#include <vector>

#include <entt/entity/registry.hpp>

#include "frame_trace.h"
#include "physics/physics_world.h"

TerrainCollision::TerrainCollision(entt::registry& entities, PhysicsWorld& physics, const Terrain& terrain)
    : entities_(entities), physics_(physics), terrain_(terrain),
      worker_([this](std::stop_token stop) { buildChunks(stop); })
{
}

TerrainCollision::~TerrainCollision()
{
    for (const auto& [coord, collider] : colliders_)
    {
        entities_.destroy(collider.entity);
    }
}

entt::entity TerrainCollision::createCollider(const TerrainChunk& chunk)
{
    const glm::vec3 origin{chunk.minimum.x, 0, chunk.minimum.z};
    std::vector<glm::vec3> vertices;
    vertices.reserve(chunk.vertices.size());
    for (const auto& vertex : chunk.vertices)
    {
        vertices.push_back(vertex.position - origin);
    }
    const auto entity = entities_.create();
    try
    {
        entities_.emplace<Transform>(entity, Transform{origin});
        physics_.attachStaticMesh(entity, vertices, chunk.indices, {.friction = 0.8f, .restitution = 0.05f});
    }
    catch (...)
    {
        entities_.destroy(entity);
        throw;
    }
    return entity;
}

void TerrainCollision::update()
{
    FrameTrace::Scope timing(FrameTrace::ColliderStreaming);
    constexpr float margin = Terrain::chunkSize / 4.0f;
    std::vector<ChunkCoord> needed;
    for (const auto& position : physics_.dynamicBodyPositions())
    {
        const auto first = Terrain::chunkAt(position.x - margin, position.z - margin);
        const auto last = Terrain::chunkAt(position.x + margin, position.z + margin);
        for (int z = first.z; z <= last.z; ++z)
        {
            for (int x = first.x; x <= last.x; ++x)
            {
                needed.push_back({x, z});
            }
        }
    }
    std::ranges::sort(needed);
    const auto unique = std::ranges::unique(needed);
    needed.erase(unique.begin(), unique.end());
    std::erase_if(colliders_, [&](const auto& entry) {
        if (std::ranges::binary_search(needed, entry.first))
        {
            return false;
        }
        entities_.destroy(entry.second.entity);
        return true;
    });
    for (const auto coord : needed)
    {
        if (!colliders_.contains(coord))
        {
            const auto entry = colliders_.try_emplace(coord,Collider{entt::null,0}).first;
            try
            {
                const auto chunk=terrain_.buildChunk(coord);
                entry->second = {createCollider(chunk),chunk.revision};
            }
            catch (...)
            {
                colliders_.erase(entry);
                throw;
            }
        }
    }
    installReady();
}

void TerrainCollision::refresh(std::span<const ChunkCoord> affected, bool immediate)
{
    FrameTrace::Scope timing(FrameTrace::ColliderStreaming);
    for (const auto coord : affected)
    {
        if (auto entry = colliders_.find(coord); entry != colliders_.end())
        {
            if (!immediate)
            {
                request(coord);
                continue;
            }
            const auto chunk = terrain_.buildChunk(coord);
            const auto replacement = createCollider(chunk);
            entities_.destroy(std::exchange(entry->second,Collider{replacement,chunk.revision}).entity);
            constexpr glm::vec3 padding{8.0f};
            physics_.activateBodies(chunk.minimum - padding, chunk.maximum + padding);
        }
    }
}

bool TerrainCollision::stale(const glm::vec3& minimum, const glm::vec3& maximum) const
{
    const auto first=Terrain::chunkAt(minimum.x,minimum.z), last=Terrain::chunkAt(maximum.x,maximum.z);
    for (int z=first.z; z<=last.z; ++z) for (int x=first.x; x<=last.x; ++x)
    {
        const auto entry=colliders_.find({x,z});
        if (entry!=colliders_.end() && entry->second.revision<terrain_.chunkRevision({x,z})) return true;
    }
    return false;
}

void TerrainCollision::request(ChunkCoord coord)
{
    {
        std::lock_guard lock(mutex_);
        if (pending_.insert(coord).second) requests_.push_back(coord);
    }
    changed_.notify_one();
}

void TerrainCollision::buildChunks(std::stop_token stop)
{
    try
    {
        std::unique_lock lock(mutex_);
        while (changed_.wait(lock,stop,[this] { return !requests_.empty() && ready_.size()<4; }) && !stop.stop_requested())
        {
            const auto coord=requests_.front();
            requests_.pop_front();
            lock.unlock();
            auto chunk=terrain_.buildChunk(coord);
            lock.lock();
            ready_.push_back(std::move(chunk));
        }
    }
    catch (...)
    {
        std::lock_guard lock(mutex_);
        workerError_=std::current_exception();
    }
}

void TerrainCollision::installReady()
{
    std::optional<TerrainChunk> chunk;
    {
        std::lock_guard lock(mutex_);
        if (workerError_) std::rethrow_exception(workerError_);
        // Do not spend CPU time rebuilding chunks that lost their last nearby body.
        std::erase_if(requests_,[this](ChunkCoord coord) {
            if (colliders_.contains(coord)) return false;
            pending_.erase(coord);
            return true;
        });
        if (!ready_.empty())
        {
            chunk.emplace(std::move(ready_.front()));
            ready_.pop_front();
            pending_.erase(chunk->coord);
        }
    }
    changed_.notify_one();
    if (!chunk) return;
    const auto entry=colliders_.find(chunk->coord);
    if (entry==colliders_.end() || entry->second.revision>=chunk->revision) return;
    if (chunk->revision!=terrain_.chunkRevision(chunk->coord))
    {
        request(chunk->coord);
        return;
    }
    // Shape creation and body mutation stay on the physics thread. Install at
    // most one completed collider per frame, keeping the old shape until ready.
    const auto replacement=createCollider(*chunk);
    entities_.destroy(std::exchange(entry->second,Collider{replacement,chunk->revision}).entity);
    constexpr glm::vec3 padding{8};
    physics_.activateBodies(chunk->minimum-padding,chunk->maximum+padding);
}
