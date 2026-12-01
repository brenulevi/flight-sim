#pragma once

#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <utility>
#include <entt/entity/registry.hpp>

#include "aircraft_crash.h"
#include "aircraft_autopilot.h"
#include "aircraft_instance.h"
#include "flight_sound.h"
#include "flight_weapons.h"
#include "effects/impact_particles.h"
#include "rendering/render_queue.h"
#include "terrain/terrain_collision.h"
#include "terrain/terrain_streamer.h"

class Material;

enum class FlightWorldMode { offline, host, client, dedicated };

enum class FlightImpactKind : std::uint8_t { dirt, metal, crash };

struct FlightImpactEffect
{
    FlightImpactKind kind;
    StaticImpact impact;
};

class FlightWorld
{
public:
    explicit FlightWorld(entt::registry& entities, FlightWorldMode mode = FlightWorldMode::offline);
    AircraftInstance& addPeerAircraft(std::uint32_t id, unsigned int spawnSlot = 0, bool player = true);
    void removePeerAircraft(std::uint32_t id) { peers_.erase(id); }
    BodyState bodyState(const AircraftInstance& pilot) const;
    BodyState bodyState(entt::entity pilot) const;
    FlightWeapons& peerWeapons(std::uint32_t id) { return *peers_.at(id).weapons; }
    void resetPeerAircraft(std::uint32_t id);
    void applyTerrainRemovals(std::span<const TerrainRemoval> removals);
    void clearReplicaTerrain();
    static constexpr std::size_t maxImpactEffects = 24;
    std::span<const FlightImpactEffect> impactEffects() const { return impactEffects_; }
    void clearImpactEffects() { impactEffects_.clear(); }
    void emitReplicaImpact(const FlightImpactEffect& effect);
    using SoundSink = std::function<void(const FlightSoundEvent&)>;
    void setSoundSink(SoundSink sink) { soundSink_ = std::move(sink); }
    void emitGunSound(const BodyState& shooter, entt::entity source) const;
    void update(float deltaSeconds);
    void streamTerrain(const glm::vec3& eye);
    void dropCube(const glm::vec3& position, const glm::vec3& forward);
    void submitTerrain(RenderQueue& queue, bool wireframe) const;
    Terrain& terrain() { return terrain_; }
    const Terrain& terrain() const { return terrain_; }
    AircraftInstance& aircraft() { return *aircraft_; }
    const AircraftInstance& aircraft() const { return *aircraft_; }
    AircraftInstance& spawnAiAircraft();
    AircraftInstance* aiAircraft() { return aiAircraft_.get(); }
    const AircraftInstance* aiAircraft() const { return aiAircraft_.get(); }
    PhysicsWorld& physics() { return physics_; }
    const PhysicsWorld& physics() const { return physics_; }
    FlightWeapons& weapons() { return weapons_; }
    const FlightWeapons& weapons() const { return weapons_; }
    void resetAircraft();
    const glm::vec3& crashPoint() const { return crashes_->point(); }

private:
    void recordImpactEffect(FlightImpactKind kind, const StaticImpact& impact);
    void emitImpactSound(FlightImpactKind kind, const StaticImpact& impact) const;

    entt::registry& entities_;
    FlightWorldMode mode_;
    std::shared_ptr<Material> material_;
    Terrain terrain_;
    std::unique_ptr<TerrainStreamer> chunks_;
    PhysicsWorld physics_;
    TerrainCollision collision_;
    ImpactParticles particles_;
    SoundSink soundSink_;
    std::vector<FlightImpactEffect> impactEffects_;
    std::optional<AircraftInstance> aircraft_;
    std::optional<AircraftCrashSystem> crashes_;
    struct PeerAircraft
    {
        std::unique_ptr<AircraftInstance> aircraft;
        std::optional<FlightWeapons> weapons;
        std::optional<AircraftCrashSystem> crashes;
    };
    std::map<std::uint32_t, PeerAircraft> peers_;
    std::unique_ptr<AircraftInstance> aiAircraft_;
    std::optional<AircraftAutopilot> autopilot_;
    std::unique_ptr<AircraftCrashSystem> aiCrashes_;
    FlightWeapons weapons_;
    entt::entity cube_ = entt::null;
};
