#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <memory>
#include <optional>
#include <random>
#include <utility>
#include <entt/entity/registry.hpp>

#include "flight_model.h"
#include "aircraft_crush.h"
#include "aircraft_structure.h"
#include "landing_gear.h"
#include "effects/aircraft_debris.h"
#include "vehicles/vehicle_instance.h"

class Material;
class Terrain;
class TerrainCollision;

// Creates a mesh hierarchy and updates its animation and rigid-body configuration.
//
// Terrain damage is progressive: beforeStep()/afterStep() run around every physics
// step and crush voxels against the ground (see AircraftCrush). Connectivity,
// rigid fragments, meshes, mass and the compound collider are committed once per
// frame by commitDamage(), so a long crash costs one rebuild per frame, not per hit.
//
// Modules take part in damage. A hit on a fuel tank punctures it, and a projectile can set
// it alight; a burning tank leaks and keeps eating the structure around it until it burns
// out, runs dry or is destroyed. A hit on an ammunition box sets off the rounds inside: the
// blast grows with them, and it can set off other boxes and ignite tanks in turn.
class AircraftInstance final : public VehicleInstance
{
public:
    static constexpr float fireChance = 0.3f;        // Per projectile hit that punctures a tank.
    static constexpr float fireBiteInterval = 0.35f; // Seconds between fire cuts.
    static constexpr float fireBiteRadius = 0.11f;
    // Radius of an ammunition box blast for the rounds inside it.
    static float blastRadius(int rounds) { return rounds > 0 ? 0.25f + 0.09f * std::cbrt(static_cast<float>(rounds)) : 0.0f; }
    // A round hitting a box sets it off with a chance equal to how full the box is. Fire
    // and blasts always do.
    static float detonationChance(int rounds, float capacity) { return capacity > 0 ? std::clamp(static_cast<float>(rounds) / capacity, 0.0f, 1.0f) : 0.0f; }
    static constexpr std::size_t maxRigidDebris = 24;
    static constexpr std::size_t maxRigidFragmentsPerCommit = 8;
    // Below this the aircraft no longer exists as one body: large pieces become rigid
    // wreckage and the remaining voxels are scattered.
    static constexpr std::size_t minimumIntactVoxels = 150;
    AircraftInstance(entt::registry& entities, PhysicsWorld& physics, const Terrain& terrain,
                     std::shared_ptr<Material> material, bool simulated = true, bool runwayStart = false,
                     const AircraftBlueprint* blueprint = nullptr);
    ~AircraftInstance() override;
    AircraftInstance(const AircraftInstance&) = delete;
    AircraftInstance& operator=(const AircraftInstance&) = delete;
    void setVisible(bool visible);
    void setReplicaPose(const BodyState& body);
    void resetReplica();
    bool applyReplicaDamage(std::span<const std::uint8_t> mask, const BodyState& body, bool emitDebris);
    std::uint32_t damageRevision() const { return damageRevision_; }
    std::span<const std::uint8_t> damageMask() const;
    void reset();
    // Immediate local damage at a world point (a sphere cut scaled by closing speed).
    void crash(const StaticImpact& impact);
    // Sweep through surviving voxels in the moving aircraft's local frame.
    std::optional<VoxelHit> traceProjectile(glm::vec3 start, glm::vec3 end,
                                           const BodyState& previous, const BodyState& current) const override;
    void projectileImpact(glm::vec3 point, glm::vec3 normal, glm::vec3 velocity, float mass, float cutRadius) override;
    bool collisionImpact(glm::vec3 localPoint, glm::vec3 normal, float closingSpeed, float energy) override;
    void setStoredRounds(int rounds) override { roundsAboard_ = std::max(0, rounds); }
    int takeLostRounds() override { return std::exchange(lostRounds_, 0); }
    std::vector<StaticImpact> takeExplosions() override { return std::exchange(explosions_, {}); }
    int roundsAboard() const { return roundsAboard_; }
    // The rounds in one ammunition box: those aboard, shared by the intact boxes by capacity.
    int boxRounds(std::size_t module) const;
    void stepMovement(float seconds) override;
    // Pass the terrain colliders so contact is handed to the crush model while they lag an edit.
    void beforeStep(float seconds, const TerrainCollision* collision = nullptr) override;
    void afterStep() override;
    void commitDamage() override;
    // Strongest yielding terrain contact since the last call.
    std::optional<StaticImpact> takeImpact() override { return std::exchange(impact_, std::nullopt); }
    void animate() override;
    void updateDebris(float seconds) override;
    void updateVisualEffects(float seconds) override;
    const AircraftStructure& structure() const { return structure_; }
    const std::optional<BodyState>& breakupBody() const { return breakupBody_; }
    std::size_t debrisCount() const { return debris_.size(); }
    std::size_t voxelDebrisCount() const { return voxelDebris_ ? voxelDebris_->system()->particles().size() : 0; }
    bool crushing() const { return crushing_; }
    entt::entity entity() const override { return entity_; }
    bool destroyed() const override { return state().obliterated; }
    bool canFire() const override { return !state().crashed; }
    float projectileRadius() const override { return projectileRadius_; }
    Aircraft& state() { return entities_.get<Aircraft>(entity_); }
    const Aircraft& state() const { return entities_.get<Aircraft>(entity_); }
    const Transform& transform() const { return entities_.get<Transform>(entity_); }
    // The smooth stock wing meshes, shown until the airframe is first damaged.
    std::span<const entt::entity> wings() const { return stockWings_; }
    std::span<const entt::entity> surfaces() const { return surfaces_; }

private:
    std::vector<glm::quat> rotations() const;
    std::vector<AircraftVoxel> cutVoxels(glm::vec3 localPoint, float radius, std::span<const glm::quat> parts);
    void emitFuelLeak(const BodyState& body, float seconds);
    enum class DamageSource { projectile, fire, explosion };
    // Leaks, fires and detonations caused by voxels removed from modules.
    void damageModules(std::span<const AircraftVoxel> chips, DamageSource source, const BodyState& body);
    void ignite(std::size_t tank);
    void detonate(std::size_t module, DamageSource source, const BodyState& body);
    void updateFire(float seconds);
    void emitFire(const BodyState& body, float seconds);
    void emitBlast(const BodyState& body, glm::vec3 local, float radius);
    entt::entity partEntity(std::size_t part) const { return part == 0 ? entity_ : surfaces_[part - 1]; }
    void setCrushing(bool crushing);
    void removeVoxels(std::span<const std::size_t> indices, const BodyState& body);
    void syncCollider();
    void restoreStructure();
    void refreshDamageMeshes();
    void spawnFragments(std::vector<AircraftFragment>& fragments, const BodyState& body);
    void obliterate(const BodyState& body, std::vector<AircraftFragment> fragments);
    entt::registry& entities_;
    PhysicsWorld& physics_;
    const Terrain& terrain_;
    entt::entity entity_ = entt::null;
    entt::entity emitter_ = entt::null;
    entt::entity engineEmitter_ = entt::null;
    std::vector<entt::entity> stockWings_;
    std::vector<entt::entity> surfaces_;
    std::vector<entt::entity> propellerModels_;
    std::vector<entt::entity> wheels_;
    std::array<float, LandingGear::maxWheels> gearCompression_{};
    AircraftStructure structure_;
    AircraftCrush crush_;
    std::vector<std::shared_ptr<const Mesh>> originalMeshes_;
    std::vector<std::size_t> meshedCounts_;
    bool voxelAirframe_ = false; // Part 0 shows its voxels instead of the smooth stock meshes.
    struct Debris { entt::entity entity; float remaining; };
    std::vector<Debris> debris_;
    std::optional<AircraftDebris> voxelDebris_;
    std::shared_ptr<ParticleSystem> engineParticles_;
    std::minstd_rand particleRandom_;
    std::optional<glm::vec3> previousSmokeOrigin_;
    float smokeCredit_ = 0;
    std::array<float, AircraftLayout::maxTanks> fuelParticleCredit_{};
    std::array<float, AircraftLayout::maxTanks> fireRemaining_{};
    std::array<float, AircraftLayout::maxTanks> fireBite_{};
    std::array<float, AircraftLayout::maxTanks> flameCredit_{};
    std::uint8_t shownBlasts_ = 0; // Detonations whose fireball has been drawn.
    std::minstd_rand damageRandom_;
    int startingRounds_ = 0;
    int roundsAboard_ = 0;
    int lostRounds_ = 0;
    std::vector<StaticImpact> explosions_;
    std::optional<StaticImpact> impact_;
    std::optional<BodyState> breakupBody_;
    std::uint32_t damageRevision_ = 0;
    mutable std::vector<std::uint8_t> damageMask_;
    bool crushing_ = false;
    bool structureDirty_ = false;
    bool colliderDirty_ = false;
    bool runwayStart_ = false;
    double startingFuelLiters_ = 0;
    float projectileRadius_ = 8.0f;
};
