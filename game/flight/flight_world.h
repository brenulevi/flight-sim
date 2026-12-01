#pragma once

#include <memory>
#include <optional>
#include <entt/entity/registry.hpp>

#include "aircraft_crash.h"
#include "aircraft_autopilot.h"
#include "aircraft_instance.h"
#include "effects/impact_particles.h"
#include "rendering/render_queue.h"
#include "terrain/terrain_collision.h"
#include "terrain/terrain_streamer.h"

class Material;

class FlightWorld
{
public:
    explicit FlightWorld(entt::registry& entities);
    void update(float deltaSeconds);
    void streamTerrain(const glm::vec3& eye);
    void dropCube(const glm::vec3& position, const glm::vec3& forward);
    void submitTerrain(RenderQueue& queue, bool wireframe) const;
    Terrain& terrain() { return terrain_; }
    const Terrain& terrain() const { return terrain_; }
    AircraftInstance& aircraft() { return aircraft_; }
    const AircraftInstance& aircraft() const { return aircraft_; }
    AircraftInstance& spawnAiAircraft();
    AircraftInstance* aiAircraft() { return aiAircraft_.get(); }
    const AircraftInstance* aiAircraft() const { return aiAircraft_.get(); }
    PhysicsWorld& physics() { return physics_; }
    const glm::vec3& crashPoint() const { return crashes_.point(); }

private:
    entt::registry& entities_;
    std::shared_ptr<Material> material_;
    Terrain terrain_;
    TerrainStreamer chunks_;
    PhysicsWorld physics_;
    TerrainCollision collision_;
    ImpactParticles particles_;
    AircraftInstance aircraft_;
    AircraftCrashSystem crashes_;
    std::unique_ptr<AircraftInstance> aiAircraft_;
    std::optional<AircraftAutopilot> autopilot_;
    std::unique_ptr<AircraftCrashSystem> aiCrashes_;
    entt::entity cube_ = entt::null;
};
