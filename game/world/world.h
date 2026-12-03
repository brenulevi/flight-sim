#pragma once

#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <span>
#include <utility>
#include <vector>
#include <entt/entity/registry.hpp>

#include "effects/impact_particles.h"
#include "rendering/render_queue.h"
#include "terrain/terrain_collision.h"
#include "terrain/terrain_streamer.h"
#include "vehicles/vehicle_instance.h"
#include "weapons/projectile_weapon.h"
#include "world_sound.h"

enum class WorldMode { offline, host, client, dedicated };

// An explosion's closing speed holds its blast radius in meters.
enum class WorldImpactKind : std::uint8_t { dirt, metal, crash, explosion };

struct WorldImpactEffect
{
    WorldImpactKind kind;
    StaticImpact impact;
};

class World
{
public:
    World(entt::registry& entities, WorldMode mode = WorldMode::offline,
          std::uint32_t seed = 42617u, bool withAirfield = false);
    virtual ~World();

    // Register or remove vehicles between updates. Each vehicle must use this
    // world's registry and physics. Client entries are replicas.
    void addVehicle(std::unique_ptr<VehicleInstance> vehicle, std::optional<WeaponDefinition> weapon = std::nullopt);
    void removeVehicle(entt::entity entity);
    ProjectileWeapon* weapon(entt::entity entity);
    const ProjectileWeapon* weapon(entt::entity entity) const;
    BodyState bodyState(const VehicleInstance& vehicle) const;
    BodyState bodyState(entt::entity entity) const;
    const glm::vec3& impactPoint(entt::entity entity) const;

    void update(float deltaSeconds);
    void streamTerrain(const glm::vec3& eye);
    void submitTerrain(RenderQueue& queue, bool wireframe) const;
    void setGroundMarker(std::optional<glm::vec3> point);
    Terrain& terrain() { return terrain_; }
    const Terrain& terrain() const { return terrain_; }
    PhysicsWorld& physics() { return physics_; }
    const PhysicsWorld& physics() const { return physics_; }

    void applyTerrainRemovals(std::span<const TerrainRemoval> removals);
    void clearReplicaTerrain();
    static constexpr std::size_t maxImpactEffects = 24;
    std::span<const WorldImpactEffect> impactEffects() const { return impactEffects_; }
    void clearImpactEffects() { impactEffects_.clear(); }
    void emitReplicaImpact(const WorldImpactEffect& effect);
    using SoundSink = std::function<void(const WorldSoundEvent&)>;
    void setSoundSink(SoundSink sink) { soundSink_ = std::move(sink); }
    void emitGunSound(glm::vec3 muzzle, entt::entity source) const;

protected:
    entt::registry& entities() { return entities_; }
    WorldMode mode() const { return mode_; }
    virtual void updateControls() {}
    virtual void stepOrdnance() {}
    void bombImpact(glm::vec3 point, glm::vec3 normal, float radius);

private:
    struct Vehicle
    {
        std::unique_ptr<VehicleInstance> instance;
        std::optional<ProjectileWeapon> weapon;
        BodyState previous{};
        BodyState current{};
        glm::vec3 impactPoint{0};
        float craterCooldown = 0;
    };

    void updateTerrainImpact(Vehicle& vehicle, float seconds);
    void refreshTerrain(std::span<const ChunkCoord> chunks);
    void recordImpactEffect(WorldImpactKind kind, const StaticImpact& impact);
    void emitImpactSound(WorldImpactKind kind, const StaticImpact& impact) const;

    entt::registry& entities_;
    WorldMode mode_;
    std::shared_ptr<Material> terrainMaterial_;
    Terrain terrain_;
    std::unique_ptr<TerrainStreamer> chunks_;
    PhysicsWorld physics_;
    TerrainCollision collision_;
    ImpactParticles particles_;
    std::shared_ptr<ParticleSystem> projectileImpacts_;
    SoundSink soundSink_;
    std::vector<WorldImpactEffect> impactEffects_;
    std::map<entt::entity, Vehicle> vehicles_;
    entt::entity impactEmitter_ = entt::null;
    entt::entity projectileEmitter_ = entt::null;
};
