#pragma once

#include <map>
#include <span>
#include <condition_variable>
#include <deque>
#include <exception>
#include <mutex>
#include <set>
#include <thread>

#include <entt/entity/fwd.hpp>

#include "terrain.h"

class PhysicsWorld;

// Owns the game's terrain colliders; must be destroyed before the registry and physics world.
class TerrainCollision
{
public:
    TerrainCollision(entt::registry& entities, PhysicsWorld& physics, const Terrain& terrain);
    ~TerrainCollision();
    TerrainCollision(const TerrainCollision&) = delete;
    TerrainCollision& operator=(const TerrainCollision&) = delete;

    void update();
    void refresh(std::span<const ChunkCoord> affected, bool immediate = true);
    // True while an installed collider in the XZ range predates a terrain edit there.
    bool stale(const glm::vec3& minimum, const glm::vec3& maximum) const;

private:
    entt::entity createCollider(const TerrainChunk& chunk);
    void request(ChunkCoord coord);
    void buildChunks(std::stop_token stop);
    void installReady();

    entt::registry& entities_;
    PhysicsWorld& physics_;
    const Terrain& terrain_;
    struct Collider { entt::entity entity; std::uint64_t revision; };
    std::map<ChunkCoord, Collider> colliders_;
    std::mutex mutex_;
    std::condition_variable_any changed_;
    std::deque<ChunkCoord> requests_;
    std::set<ChunkCoord> pending_;
    std::deque<TerrainChunk> ready_;
    std::exception_ptr workerError_;
    // Join before any worker-accessed data or the owning world's terrain is destroyed.
    std::jthread worker_;
};
