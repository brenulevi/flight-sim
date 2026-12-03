#pragma once

#include <vector>

#include "physics/physics_world.h"
#include "voxel/voxel_trace.h"

class TerrainCollision;

struct ReplicatedVehiclePose { BodyState body; };

// A vehicle owns its entities and movement model. World calls these hooks around
// the fixed physics step and commits deferred damage once per frame.
class VehicleInstance
{
public:
    virtual ~VehicleInstance() = default;
    virtual entt::entity entity() const = 0;
    virtual bool destroyed() const { return false; }
    virtual bool canFire() const { return !destroyed(); }
    virtual void updateDebris(float) {}
    virtual void stepMovement(float) {}
    virtual void beforeStep(float, const TerrainCollision*) {}
    virtual void afterStep() {}
    virtual void commitDamage() {}
    virtual std::optional<StaticImpact> takeImpact() { return std::nullopt; }
    virtual void updateVisualEffects(float) {}
    virtual void animate() {}

    // A zero radius opts out of projectile tracing. Hit normals are world-space.
    virtual float projectileRadius() const { return 0.0f; }
    virtual std::optional<VoxelHit> traceProjectile(glm::vec3, glm::vec3, const BodyState&, const BodyState&) const
    {
        return std::nullopt;
    }
    // Projectile contacts are in world space. Dynamic contacts use a local point.
    virtual void projectileImpact(glm::vec3, glm::vec3, glm::vec3, float, float) {}
    virtual bool collisionImpact(glm::vec3, glm::vec3, float, float)
    {
        return false;
    }
    // The rounds its weapon still has aboard, set before each step, and the rounds
    // destroyed since the last call (an ammunition box that blew up).
    virtual void setStoredRounds(int) {}
    virtual int takeLostRounds() { return 0; }
    // Explosions since the last call, in world space; the closing speed holds the blast radius.
    virtual std::vector<StaticImpact> takeExplosions() { return {}; }
};
