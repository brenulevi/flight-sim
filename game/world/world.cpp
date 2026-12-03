#include "world.h"

#include <algorithm>
#include <cmath>
#include <glm/geometric.hpp>

#include "frame_trace.h"
#include "rendering/material.h"
#include "rendering/shader.h"
#include "world_assets.h"

World::World(entt::registry& entities, WorldMode mode, std::uint32_t seed, bool withAirfield)
    : entities_(entities), mode_(mode),
      terrain_(seed, mode == WorldMode::host || mode == WorldMode::dedicated, withAirfield),
      physics_(entities_), collision_(entities_, physics_, terrain_)
{
    if (mode == WorldMode::dedicated) return;
    terrainMaterial_ = createTerrainMaterial(withAirfield);
    chunks_ = std::make_unique<TerrainStreamer>(terrain_);
    projectileImpacts_ = std::make_shared<ParticleSystem>(4096);
    impactEmitter_ = entities_.create();
    entities_.emplace<ParticleEmitter>(impactEmitter_, particles_.system());
    projectileEmitter_ = entities_.create();
    entities_.emplace<ParticleEmitter>(projectileEmitter_, projectileImpacts_);
}

World::~World()
{
    if (projectileEmitter_ != entt::null) entities_.destroy(projectileEmitter_);
    if (impactEmitter_ != entt::null) entities_.destroy(impactEmitter_);
}

void World::addVehicle(std::unique_ptr<VehicleInstance> instance, std::optional<WeaponDefinition> definition)
{
    const auto entity = instance->entity();
    Vehicle vehicle{std::move(instance), std::nullopt};
    if (definition)
    {
        vehicle.weapon.emplace(*definition, mode_ != WorldMode::dedicated);
        if (auto particles = vehicle.weapon->particles())
            entities_.emplace<ParticleEmitter>(entity, std::move(particles));
    }
    vehicles_.emplace(entity, std::move(vehicle));
}

void World::removeVehicle(entt::entity entity)
{
    vehicles_.erase(entity);
}

ProjectileWeapon* World::weapon(entt::entity entity)
{
    auto& weapon = vehicles_.at(entity).weapon;
    return weapon ? &*weapon : nullptr;
}

const ProjectileWeapon* World::weapon(entt::entity entity) const
{
    const auto& weapon = vehicles_.at(entity).weapon;
    return weapon ? &*weapon : nullptr;
}

BodyState World::bodyState(const VehicleInstance& vehicle) const
{
    if (vehicle.destroyed()) return {entities_.get<Transform>(vehicle.entity()), glm::vec3{0}, glm::vec3{0}};
    if (const auto* replica = entities_.try_get<ReplicatedVehiclePose>(vehicle.entity())) return replica->body;
    return physics_.bodyState(vehicle.entity());
}

BodyState World::bodyState(entt::entity entity) const
{
    if (const auto vehicle = vehicles_.find(entity); vehicle != vehicles_.end()) return bodyState(*vehicle->second.instance);
    if (const auto* replica = entities_.try_get<ReplicatedVehiclePose>(entity)) return replica->body;
    return physics_.bodyState(entity);
}

const glm::vec3& World::impactPoint(entt::entity entity) const
{
    return vehicles_.at(entity).impactPoint;
}

void World::applyTerrainRemovals(std::span<const TerrainRemoval> removals)
{
    if (const auto affected = terrain_.applyRemovals(removals); chunks_) chunks_->refresh(affected, false);
}

void World::clearReplicaTerrain()
{
    if (const auto affected = terrain_.clearEdits(); chunks_) chunks_->refresh(affected, false);
    particles_.system()->clear();
    if (projectileImpacts_) projectileImpacts_->clear();
}

void World::emitGunSound(glm::vec3 muzzle, entt::entity source) const
{
    if (soundSink_) soundSink_({WorldSound::gun, muzzle, source});
}

void World::emitImpactSound(WorldImpactKind kind, const StaticImpact& impact) const
{
    if (!soundSink_) return;
    switch (kind)
    {
    case WorldImpactKind::dirt:
        soundSink_({WorldSound::dirt, impact.point});
        break;
    case WorldImpactKind::metal:
        soundSink_({WorldSound::metal, impact.point});
        break;
    case WorldImpactKind::crash:
        soundSink_({WorldSound::crash, impact.point, entt::null, std::clamp(impact.closingSpeed / 55.0f, 0.30f, 1.0f)});
        break;
    case WorldImpactKind::explosion:
        soundSink_({WorldSound::explosion, impact.point, entt::null, std::clamp(impact.closingSpeed / 1.2f, 0.40f, 1.0f)});
        break;
    }
}

void World::recordImpactEffect(WorldImpactKind kind, const StaticImpact& impact)
{
    FrameTrace::impact();
    emitImpactSound(kind, impact);
    if ((mode_ == WorldMode::host || mode_ == WorldMode::dedicated) && impactEffects_.size() < maxImpactEffects)
        impactEffects_.push_back({kind, impact});
}

void World::emitReplicaImpact(const WorldImpactEffect& effect)
{
    FrameTrace::impact();
    emitImpactSound(effect.kind, effect.impact);
    // A replica draws an explosion's fireball from its aircraft's detonation bits.
    if (effect.kind == WorldImpactKind::explosion) return;
    if (effect.kind == WorldImpactKind::crash) particles_.emit(effect.impact);
    else if (projectileImpacts_)
        emitProjectileImpact(*projectileImpacts_, effect.impact.point, effect.impact.normal, effect.kind == WorldImpactKind::metal);
}

void World::refreshTerrain(std::span<const ChunkCoord> chunks)
{
    if (chunks.empty()) return;
    collision_.refresh(chunks, false);
    if (chunks_) chunks_->refresh(chunks, false);
}

void World::updateTerrainImpact(Vehicle& vehicle, float seconds)
{
    constexpr float craterInterval = 0.12f;
    vehicle.craterCooldown = std::max(0.0f, vehicle.craterCooldown - seconds);
    const auto impact = vehicle.instance->takeImpact();
    if (!impact) return;
    vehicle.impactPoint = impact->point;
    if (impact->closingSpeed < 6.0f || vehicle.craterCooldown > 0) return;
    vehicle.craterCooldown = craterInterval;
    refreshTerrain(terrain_.carveCrater(impact->point, impact->normal, impact->velocity));
    if (chunks_) particles_.emit(*impact);
    recordImpactEffect(WorldImpactKind::crash, *impact);
}

void World::bombImpact(glm::vec3 point, glm::vec3 normal, float radius)
{
    refreshTerrain(terrain_.carveBlast(point, normal, radius));
    if (chunks_) particles_.emitBlast(point, normal, radius);
    recordImpactEffect(WorldImpactKind::explosion, {point, normal, radius, {}});
}

void World::update(float deltaSeconds)
{
    if (mode_ == WorldMode::client)
    {
        if (projectileImpacts_) projectileImpacts_->update(deltaSeconds);
        particles_.step(deltaSeconds, terrain_);
        for (auto& [entity, vehicle] : vehicles_)
        {
            if (vehicle.weapon) vehicle.weapon->stepEffects(deltaSeconds);
            vehicle.instance->updateVisualEffects(deltaSeconds);
        }
        return;
    }

    collision_.update();
    std::vector<ChunkCoord> bulletEdits;
    physics_.update(deltaSeconds, [&](float seconds) {
        for (auto& [entity, vehicle] : vehicles_)
        {
            vehicle.previous = bodyState(*vehicle.instance);
            vehicle.instance->updateDebris(seconds);
            // An unlimited reserve leaves only the gun's feed to blow up.
            if (vehicle.weapon) vehicle.instance->setStoredRounds(vehicle.weapon->roundsAboard().value_or(vehicle.weapon->ammunition()));
        }
        updateControls();
        if (chunks_) particles_.step(seconds, terrain_);
        if (projectileImpacts_) projectileImpacts_->update(seconds);
        for (auto& [entity, vehicle] : vehicles_) vehicle.instance->stepMovement(seconds);
        for (auto& [entity, vehicle] : vehicles_) vehicle.instance->beforeStep(seconds, &collision_);
    }, [&] {
        for (auto& [entity, vehicle] : vehicles_)
        {
            vehicle.instance->afterStep();
            vehicle.current = bodyState(*vehicle.instance);
        }
        for (const auto& impact : physics_.dynamicImpacts())
        {
            const auto first = vehicles_.find(impact.first);
            const auto second = vehicles_.find(impact.second);
            if (first == vehicles_.end() || second == vehicles_.end()) continue;
            // The physics solver resolves the impulse. Both vehicles share the damage energy.
            const float energy = impact.energy * 0.5f;
            const bool firstDamaged = first->second.instance->collisionImpact(
                impact.firstLocalPoint, -impact.normal, impact.closingSpeed, energy);
            const bool secondDamaged = second->second.instance->collisionImpact(
                impact.secondLocalPoint, impact.normal, impact.closingSpeed, energy);
            if (firstDamaged || secondDamaged)
            {
                if (projectileImpacts_) emitProjectileImpact(*projectileImpacts_, impact.point, -impact.normal, true);
                recordImpactEffect(WorldImpactKind::metal, {impact.point, -impact.normal, impact.closingSpeed, {}});
            }
        }
        const auto trace = [&](glm::vec3 start, glm::vec3 end, entt::entity owner) -> std::optional<ProjectileHit> {
            std::optional<ProjectileHit> nearest;
            if (const auto hit = terrain_.trace(start, end))
                nearest = ProjectileHit{hit->fraction, glm::mix(start, end, hit->fraction), hit->normal};
            for (const auto& [entity, vehicle] : vehicles_)
            {
                const auto& target = *vehicle.instance;
                if (entity == owner || target.destroyed()) continue;
                const float radius = target.projectileRadius();
                if (radius <= 0.0f) continue;
                const auto& previous = vehicle.previous;
                const auto& current = vehicle.current;
                const auto offset = start - previous.transform.position;
                const auto sweep = end - current.transform.position - offset;
                const float fraction = std::clamp(-glm::dot(offset, sweep) /
                    std::max(1e-8f, glm::dot(sweep, sweep)), 0.0f, 1.0f);
                const auto closest = offset + sweep * fraction;
                if (glm::dot(closest, closest) > radius * radius) continue;
                const auto hit = target.traceProjectile(start, end, previous, current);
                if (!hit || (nearest && hit->fraction >= nearest->fraction)) continue;
                // Match the hit point to the end-of-step pose where damage is applied.
                const auto a = glm::conjugate(previous.transform.rotation) * (start - previous.transform.position);
                const auto b = glm::conjugate(current.transform.rotation) * (end - current.transform.position);
                const auto point = current.transform.position + current.transform.rotation * glm::mix(a, b, hit->fraction);
                nearest = ProjectileHit{hit->fraction, point, hit->normal, entity};
            }
            return nearest;
        };
        const auto impact = [&](const ProjectileHit& hit, glm::vec3 velocity, const WeaponDefinition& weapon) {
            recordImpactEffect(hit.entity == entt::null ? WorldImpactKind::dirt : WorldImpactKind::metal,
                               {hit.point, hit.normal, 0.0f, velocity});
            if (hit.entity == entt::null)
            {
                const float energy = 0.5f * weapon.projectileMass * glm::dot(velocity, velocity);
                const float radius = weapon.terrainCutRadius * std::clamp(std::sqrt(energy / 2888.0f), 0.5f, 2.0f);
                const auto affected = terrain_.carveBullet(hit.point, hit.normal, radius);
                bulletEdits.insert(bulletEdits.end(), affected.begin(), affected.end());
            }
            else
                vehicles_.at(hit.entity).instance->projectileImpact(
                    hit.point, hit.normal, velocity, weapon.projectileMass, weapon.vehicleCutRadius);
        };
        for (auto& [entity, vehicle] : vehicles_)
        {
            if (!vehicle.weapon) continue;
            auto& weapon = *vehicle.weapon;
            const auto ammunition = weapon.ammunition();
            weapon.step(PhysicsWorld::fixedStep, vehicle.previous, entity, vehicle.instance->canFire(), trace, impact);
            if (weapon.ammunition() < ammunition)
                emitGunSound(Ballistics::muzzlePosition(vehicle.previous, weapon.definition()), entity);
        }
        stepOrdnance();
        // Rounds lost when an ammunition box blew up, from fire or from this step's hits.
        for (auto& [entity, vehicle] : vehicles_)
        {
            if (const int lost = vehicle.instance->takeLostRounds(); lost > 0 && vehicle.weapon) vehicle.weapon->discardRounds(lost);
            for (const auto& explosion : vehicle.instance->takeExplosions()) recordImpactEffect(WorldImpactKind::explosion, explosion);
        }
    });

    std::ranges::sort(bulletEdits);
    const auto duplicateEdits = std::ranges::unique(bulletEdits);
    bulletEdits.erase(duplicateEdits.begin(), duplicateEdits.end());
    refreshTerrain(bulletEdits);
    for (auto& [entity, vehicle] : vehicles_)
    {
        vehicle.instance->commitDamage();
        updateTerrainImpact(vehicle, deltaSeconds);
        vehicle.instance->updateVisualEffects(deltaSeconds);
        vehicle.instance->animate();
    }
}

void World::streamTerrain(const glm::vec3& eye)
{
    if (chunks_) chunks_->update(Terrain::chunkAt(eye.x, eye.z));
}

void World::submitTerrain(RenderQueue& queue, bool wireframe) const
{
    if (chunks_) chunks_->submit(queue, *terrainMaterial_, wireframe);
}

void World::setGroundMarker(std::optional<glm::vec3> point)
{
    if (!terrainMaterial_) return;
    auto& shader = terrainMaterial_->shader();
    shader.use();
    shader.setFloat("groundMarkerEnabled", point.has_value() ? 1.0f : 0.0f);
    if (point) shader.setVec3("groundMarkerCenter", *point);
}
