#include "flight_world.h"

#include <algorithm>
#include <glm/geometric.hpp>
#include <vector>
#include "flight_assets.h"
#include "flight_math.h"
#include "frame_trace.h"
#include "rendering/material.h"

namespace { constexpr float cubeHalfSize = 4.0f; }

FlightWorld::FlightWorld(entt::registry& entities, FlightWorldMode mode)
    : entities_(entities), mode_(mode),
      material_(mode == FlightWorldMode::dedicated ? nullptr : createFlightMaterial()),
      terrain_(42617u, mode == FlightWorldMode::host || mode == FlightWorldMode::dedicated),
      physics_(entities_), collision_(entities_, physics_, terrain_),
      weapons_(WeaponDefinition{}, mode != FlightWorldMode::dedicated)
{
    if (mode == FlightWorldMode::dedicated) return;

    chunks_ = std::make_unique<TerrainStreamer>(terrain_);
    aircraft_.emplace(entities_, physics_, terrain_, material_, mode != FlightWorldMode::client);
    if (mode != FlightWorldMode::client)
        crashes_.emplace(*aircraft_, terrain_, collision_, chunks_.get(), particles_);
    entities_.emplace<ParticleEmitter>(entities_.create(), particles_.system());
    entities_.emplace<ParticleEmitter>(entities_.create(), weapons_.particles());
    if (mode != FlightWorldMode::offline)
    {
        entities_.emplace<PlayerAircraft>(aircraft().entity());
        if (mode == FlightWorldMode::client)
        {
            const auto altitude = terrain_.heightAt(0, 0) + 380.0f;
            aircraft().setReplicaPose({{{0, altitude, 0}}, glm::vec3{0}, glm::vec3{0}});
            aircraft().setVisible(false);
        }
        return;
    }

    cube_ = entities_.create();
    entities_.emplace<Transform>(cube_);
    entities_.emplace<MeshRenderer>(cube_, createPhysicsCube(cubeHalfSize), material_);
    physics_.attachBox(cube_, glm::vec3{cubeHalfSize}, 12.0f);
}

AircraftInstance& FlightWorld::addPeerAircraft(std::uint32_t id, unsigned int spawnSlot, bool player)
{
    auto material = material_ ? std::make_shared<Material>(*material_) : nullptr;
    if (material) material->tint = {0.60f, 0.85f, 1.0f};
    auto instance = std::make_unique<AircraftInstance>(
        entities_, physics_, terrain_, std::move(material), mode_ != FlightWorldMode::client);
    if (player) entities_.emplace<PlayerAircraft>(instance->entity());
    auto& peer = peers_.try_emplace(id).first->second;
    peer.aircraft = std::move(instance);
    auto& aircraft = *peer.aircraft;
    if (mode_ != FlightWorldMode::client)
    {
        peer.weapons.emplace(WeaponDefinition{}, bool(material_));
        if (material_) entities_.emplace<ParticleEmitter>(aircraft.entity(), peer.weapons->particles());
        peer.crashes.emplace(aircraft, terrain_, collision_, chunks_.get(), particles_);
        auto body = physics_.bodyState(aircraft.entity());
        const auto heading = aircraft.state().aim;
        const auto right = glm::cross(heading, glm::vec3{0, 1, 0});
        body.transform.position = heading * (80.0f * spawnSlot) + right * (spawnSlot % 2 ? 35.0f : -35.0f);
        auto& position = body.transform.position;
        position.y = terrain_.heightAt(position.x, position.z) + 380.0f;
        physics_.resetBody(aircraft.entity(), body.transform, body.linearVelocity, body.angularVelocity);
    }
    else aircraft.setVisible(false);

    return aircraft;
}

BodyState FlightWorld::bodyState(const AircraftInstance& pilot) const
{
    if (pilot.state().obliterated) return {pilot.transform(), glm::vec3{0}, glm::vec3{0}};
    return bodyState(pilot.entity());
}

BodyState FlightWorld::bodyState(entt::entity pilot) const
{
    if (const auto* replica = entities_.try_get<ReplicatedFlightPose>(pilot)) return replica->body;
    return physics_.bodyState(pilot);
}

void FlightWorld::resetAircraft()
{
    aircraft().reset();
    weapons_.reset();
}

void FlightWorld::resetPeerAircraft(std::uint32_t id)
{
    auto& peer = peers_.at(id);
    peer.aircraft->reset();
    peer.weapons->reset();
}

void FlightWorld::applyTerrainRemovals(std::span<const TerrainRemoval> removals)
{
    chunks_->refresh(terrain_.applyRemovals(removals), false);
}

void FlightWorld::clearReplicaTerrain()
{
    chunks_->refresh(terrain_.clearEdits(), false);
    particles_.system()->clear();
}

void FlightWorld::emitGunSound(const BodyState& shooter, entt::entity source) const
{
    if (soundSink_) soundSink_({FlightSound::gun, Ballistics::muzzlePosition(shooter), source});
}

void FlightWorld::emitImpactSound(FlightImpactKind kind, const StaticImpact& impact) const
{
    if (!soundSink_) return;
    switch (kind)
    {
    case FlightImpactKind::dirt:
        soundSink_({FlightSound::dirt, impact.point});
        break;
    case FlightImpactKind::metal:
        soundSink_({FlightSound::metal, impact.point});
        break;
    case FlightImpactKind::crash:
        soundSink_({FlightSound::crash, impact.point, entt::null, std::clamp(impact.closingSpeed / 55.0f, 0.30f, 1.0f)});
        break;
    }
}

void FlightWorld::recordImpactEffect(FlightImpactKind kind, const StaticImpact& impact)
{
    FrameTrace::impact();
    emitImpactSound(kind, impact);
    if ((mode_ == FlightWorldMode::host || mode_ == FlightWorldMode::dedicated) && impactEffects_.size() < maxImpactEffects)
        impactEffects_.push_back({kind, impact});
}

void FlightWorld::emitReplicaImpact(const FlightImpactEffect& effect)
{
    FrameTrace::impact();
    emitImpactSound(effect.kind, effect.impact);
    if (effect.kind == FlightImpactKind::crash) particles_.emit(effect.impact);
    else weapons_.emitImpact(effect.impact.point, effect.impact.normal, effect.kind == FlightImpactKind::metal);
}

AircraftInstance& FlightWorld::spawnAiAircraft()
{
    if (aiAircraft_) return *aiAircraft_;
    auto material = material_ ? std::make_shared<Material>(*material_) : nullptr;
    if (material) material->tint = {0.60f, 0.85f, 1.0f};
    aiAircraft_ = std::make_unique<AircraftInstance>(entities_, physics_, terrain_, std::move(material));
    const auto player = aircraft_ ? aircraft().transform() : aiAircraft_->transform();
    auto direction = player.rotation * glm::vec3{0, 0, -1};
    direction.y = 0;
    direction = glm::length(direction) > 0.01f ? glm::normalize(direction) : glm::vec3{0, 0, -1};
    const auto right = glm::cross(direction, glm::vec3{0, 1, 0});
    // Leave enough distance to see the AI above the patrol's highest terrain from the chase camera.
    auto position = player.position + direction * 1800.0f + right * 100.0f;
    autopilot_.emplace(terrain_, position + right * AircraftAutopilot::patrolRadius, player.position.y);
    position.y = autopilot_->cruiseAltitude();
    const auto rotation = glm::quatLookAtRH(direction, glm::vec3{0, 1, 0}) *
                          glm::angleAxis(glm::radians(1.8f), glm::vec3{1, 0, 0});
    aiAircraft_->state().aim = direction;
    physics_.resetBody(aiAircraft_->entity(), {position, rotation}, direction * AircraftAutopilot::cruiseSpeed, glm::vec3{0});
    aiCrashes_ = std::make_unique<AircraftCrashSystem>(*aiAircraft_, terrain_, collision_, chunks_.get(), particles_);
    return *aiAircraft_;
}

void FlightWorld::update(float deltaSeconds)
{
    if (mode_ == FlightWorldMode::client)
    {
        weapons_.stepEffects(deltaSeconds);
        particles_.step(deltaSeconds, terrain_);
        aircraft().updateVoxelDebris(deltaSeconds);
        for (auto& [id, peer] : peers_) peer.aircraft->updateVoxelDebris(deltaSeconds);
        return;
    }
    collision_.update();
    struct Pilot
    {
        AircraftInstance& aircraft;
        FlightWeapons* weapons;
        AircraftCrashSystem& crashes;
        BodyState previous{};
        BodyState current{};
    };
    std::vector<Pilot> pilots;
    pilots.reserve(peers_.size() + 2);
    if (aircraft_) pilots.push_back({aircraft(), &weapons_, *crashes_});
    if (aiAircraft_) pilots.push_back({*aiAircraft_, nullptr, *aiCrashes_});
    for (auto& [id, peer] : peers_) pilots.push_back({*peer.aircraft, &*peer.weapons, *peer.crashes});

    std::vector<ChunkCoord> bulletEdits;
    physics_.update(deltaSeconds, [&](float seconds) {
        for (auto& pilot : pilots)
        {
            pilot.previous = bodyState(pilot.aircraft);
            pilot.aircraft.updateDebris(seconds);
        }
        if (aiAircraft_ && !aiAircraft_->state().obliterated)
            autopilot_->update(aiAircraft_->state(), physics_.bodyState(aiAircraft_->entity()), terrain_);
        if (material_) particles_.step(seconds, terrain_);
        const auto view = entities_.view<Aircraft>();
        for (const auto entity : view) stepAircraft(physics_, entity, view.get<Aircraft>(entity), seconds);
        for (auto& pilot : pilots) pilot.aircraft.beforeStep(seconds, &collision_);
    }, [&] {
        for (auto& pilot : pilots)
        {
            pilot.aircraft.afterStep();
            pilot.current = bodyState(pilot.aircraft);
        }
        const auto findAircraft = [&](entt::entity entity) -> AircraftInstance* {
            const auto pilot = std::ranges::find_if(pilots, [entity](const Pilot& candidate) {
                return candidate.aircraft.entity() == entity;
            });
            return pilot == pilots.end() ? nullptr : &pilot->aircraft;
        };
        for (const auto& impact : physics_.dynamicImpacts())
        {
            auto* first = findAircraft(impact.first);
            auto* second = findAircraft(impact.second);
            if (!first || !second) continue;
            // Jolt resolves the contact impulse. The two airframes share the damage energy.
            const float energyPerAircraft = impact.energy * 0.5f;
            const bool firstDamaged = first->collisionImpact(impact.firstLocalPoint, -impact.normal,
                                                              impact.closingSpeed, energyPerAircraft);
            const bool secondDamaged = second->collisionImpact(impact.secondLocalPoint, impact.normal,
                                                                impact.closingSpeed, energyPerAircraft);
            if (firstDamaged || secondDamaged)
            {
                weapons_.emitImpact(impact.point, -impact.normal, true);
                recordImpactEffect(FlightImpactKind::metal, {impact.point, -impact.normal, impact.closingSpeed, {}});
            }
        }
        const auto trace = [&](glm::vec3 start, glm::vec3 end, entt::entity owner) -> std::optional<ProjectileHit> {
            std::optional<ProjectileHit> nearest;
            if (const auto hit = terrain_.trace(start,end))
                nearest = ProjectileHit{hit->fraction,glm::mix(start,end,hit->fraction),hit->normal};
            for (const auto& pilot : pilots)
            {
                auto* target = &pilot.aircraft;
                const auto& previous = pilot.previous;
                if (target->entity()==owner || target->state().obliterated) continue;
                const auto& current = pilot.current;
                // Reject shots that never pass within the aircraft's bounding sphere.
                const auto offset = start - previous.transform.position;
                const auto sweep = end - current.transform.position - offset;
                const float fraction = std::clamp(-glm::dot(offset, sweep) /
                    std::max(1e-8f, glm::dot(sweep, sweep)), 0.0f, 1.0f);
                const auto closest = offset + sweep * fraction;
                if (glm::dot(closest, closest) > 8.0f * 8.0f) continue;
                const auto hit = target->traceProjectile(start,end,previous,current);
                if (!hit || (nearest && hit->fraction>=nearest->fraction)) continue;
                // Carry the hit's local point to the end-of-step pose, where damage
                // is committed, so a fast-moving wing is cut at the voxel we hit.
                const auto a = glm::conjugate(previous.transform.rotation)*(start-previous.transform.position);
                const auto b = glm::conjugate(current.transform.rotation)*(end-current.transform.position);
                const auto point = current.transform.position+current.transform.rotation*glm::mix(a,b,hit->fraction);
                nearest = ProjectileHit{hit->fraction,point,hit->normal,target->entity()};
            }
            return nearest;
        };
        const auto impact = [&](const ProjectileHit& hit, glm::vec3 velocity, const WeaponDefinition& weapon) {
            recordImpactEffect(hit.entity == entt::null ? FlightImpactKind::dirt : FlightImpactKind::metal,
                               {hit.point, hit.normal, 0.0f, velocity});
            if (hit.entity==entt::null)
            {
                const float energy = 0.5f*weapon.projectileMass*glm::dot(velocity,velocity);
                const float radius = weapon.terrainCutRadius*std::clamp(std::sqrt(energy/2888.0f),0.5f,2.0f);
                const auto affected = terrain_.carveBullet(hit.point,hit.normal,radius);
                bulletEdits.insert(bulletEdits.end(),affected.begin(),affected.end());
            }
            else if (auto* target = findAircraft(hit.entity))
                target->projectileImpact(hit.point,hit.normal,velocity,weapon.projectileMass,weapon.aircraftCutRadius);
        };
        for (auto& pilot : pilots)
        {
            if (!pilot.weapons) continue;
            const auto ammunition = pilot.weapons->ammunition();
            const auto entity = pilot.aircraft.entity();
            pilot.weapons->step(PhysicsWorld::fixedStep, pilot.previous, entity, !pilot.aircraft.state().crashed, trace, impact);
            if (pilot.weapons->ammunition() < ammunition) emitGunSound(pilot.previous, entity);
        }
    });
    std::ranges::sort(bulletEdits);
    const auto duplicateEdits = std::ranges::unique(bulletEdits);
    bulletEdits.erase(duplicateEdits.begin(),duplicateEdits.end());
    if (!bulletEdits.empty())
    {
        collision_.refresh(bulletEdits,false);
        if (chunks_) chunks_->refresh(bulletEdits,false);
    }
    for (auto& pilot : pilots)
    {
        pilot.aircraft.commitDamage();
        if (const auto impact = pilot.crashes.update(deltaSeconds)) recordImpactEffect(FlightImpactKind::crash, *impact);
        pilot.aircraft.updateVoxelDebris(deltaSeconds);
        pilot.aircraft.animate();
    }
}

void FlightWorld::streamTerrain(const glm::vec3& eye)
{
    if (chunks_) chunks_->update(Terrain::chunkAt(eye.x, eye.z));
}

void FlightWorld::dropCube(const glm::vec3& position, const glm::vec3& forward)
{
    if (cube_ == entt::null) return;
    auto center = position + forward * 155.0f;
    center.y = std::max(center.y, terrain_.heightAt(center.x, center.z) + cubeHalfSize + 25.0f);
    const auto direction = glm::normalize(glm::vec3{forward.x, 0, forward.z});
    const auto tilt = glm::angleAxis(0.32f, glm::normalize(glm::vec3{1.0f, 0.0f, -0.6f}));
    physics_.resetBody(cube_, {center, tilt}, direction * 2.0f, {0.22f, 0.35f, -0.15f});
}

void FlightWorld::submitTerrain(RenderQueue& queue, bool wireframe) const
{
    if (chunks_) chunks_->submit(queue, *material_, wireframe);
}
