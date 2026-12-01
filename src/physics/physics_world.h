#pragma once

#include <memory>
#include <functional>
#include <optional>
#include <span>

#include <entt/entity/fwd.hpp>

#include "ecs/components.h"

class Terrain;
struct ChunkCoord;

struct BodyState
{
    Transform transform;
    glm::vec3 linearVelocity;
    glm::vec3 angularVelocity;
};

struct BoxCollider
{
    glm::vec3 center;
    glm::vec3 halfExtents;
};

struct TerrainImpact
{
    glm::vec3 point;
    glm::vec3 normal;
    float closingSpeed;
    glm::vec3 velocity;
};

class PhysicsWorld
{
public:
    explicit PhysicsWorld(entt::registry& registry);
    ~PhysicsWorld();

    void attachBox(entt::entity entity, const glm::vec3& halfExtents, float mass);
    void attachCompound(entt::entity entity, std::span<const BoxCollider> boxes, float mass);
    void detachBody(entt::entity entity);
    void watchTerrainImpacts(entt::entity entity);
    std::optional<TerrainImpact> takeTerrainImpact();
    void refreshTerrain(const Terrain& terrain, std::span<const ChunkCoord> affected);
    void resetBody(entt::entity entity, const Transform& transform, const glm::vec3& linearVelocity,
                   const glm::vec3& angularVelocity);
    BodyState bodyState(entt::entity entity) const;
    void applyForceAndTorque(entt::entity entity, const glm::vec3& force, const glm::vec3& torque);
    bool update(float deltaSeconds, const Terrain& terrain, const std::function<void(float)>& beforeStep = {},
                const std::function<void()>& afterStep = {});

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};
