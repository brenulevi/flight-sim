#include "aircraft_instance.h"

#include <algorithm>
#include <cmath>
#include <optional>
#include "aircraft_blueprint.h"
#include "aircraft_weapon.h"
#include "airplane_mesh.h"
#include "flight_math.h"
#include "frame_trace.h"
#include "terrain/airfield.h"
#include "terrain/terrain.h"
#include "terrain/terrain_collision.h"

namespace
{
    constexpr BodyProperties bodyProperties{.friction=0.65f,.restitution=0,.damping=0,.reportDynamicImpacts=true};
    constexpr int stockFlightFuelLiters = 24;

}

AircraftInstance::AircraftInstance(entt::registry& entities, PhysicsWorld& physics, const Terrain& terrain,
                                   std::shared_ptr<Material> material, bool simulated, bool runwayStart,
                                   const AircraftBlueprint* blueprint)
    : entities_(entities),physics_(physics),terrain_(terrain),structure_(blueprint),crush_(terrain),runwayStart_(runwayStart)
{
    const auto& layout = structure_.layout();
    startingFuelLiters_ = blueprint ? blueprint->loadoutCapacity().loadedFuel(layout.loadout) : stockFlightFuelLiters;
    startingRounds_ = roundsAboard_ = blueprint ? blueprint->loadoutCapacity().loadedRounds(layout.loadout) : aircraftWeapon.ammunition;
    const auto parts = structure_.partCount();
    const auto pivots = structure_.pivots();
    const bool smooth = material && structure_.stockAppearance();
    std::optional<AirplaneMesh> meshes;
    if (smooth) meshes.emplace();
    const auto create=[&](auto mesh,entt::entity parent,glm::vec3 position) {
        const auto e=entities_.create();
        entities_.emplace<Transform>(e,Transform{position});
        if (material) entities_.emplace<MeshRenderer>(e, mesh, material, bool(mesh));
        if (parent!=entt::null) entities_.emplace<Parent>(e,parent);
        return e;
    };
    originalMeshes_.resize(parts);
    meshedCounts_.resize(parts);
    if (material)
        for (std::size_t i = 0; i < parts; ++i)
        {
            if (smooth && i == 0) originalMeshes_[i] = meshes->airframe();
            else if (smooth && i <= 4) originalMeshes_[i] = meshes->surface(i - 1);
            else if (structure_.part(i).count()) originalMeshes_[i] = AirplaneMesh::uploadVoxels(structure_.part(i), -pivots[i]);
        }
    entity_ = create(originalMeshes_[0], entt::null, glm::vec3{0});
    auto& aircraft = entities_.emplace<Aircraft>(entity_);
    damageRandom_.seed(entt::to_integral(entity_) + 7u);
    aircraft.aim = directionFromAngles(-0.5f, 0);
    aircraft.fuelLiters = startingFuelLiters_;
    if (smooth)
        for (std::size_t i = 0; i < 2; ++i)
            stockWings_.push_back(create(meshes->wing(i), entity_, AirplaneMesh::wingCenters[i]));
    for (std::size_t i = 1; i < parts; ++i)
        surfaces_.push_back(create(originalMeshes_[i], entity_, pivots[i]));
    if (material)
    {
        for (std::size_t i = 0; i < layout.propellers.size(); ++i)
        {
            const auto pose = AirplaneMesh::propellerTransform(structure_.propellers()[i].mount, layout.propellers[i]);
            const auto model = create(AirplaneMesh::propeller(), entity_, pose.position);
            entities_.get<Transform>(model) = pose;
            propellerModels_.push_back(model);
        }
        for (std::size_t i = 0; i < layout.wheels.size() && i < LandingGear::maxWheels; ++i)
        {
            const auto hub = structure_.wheelHub(i);
            wheels_.push_back(create(AirplaneMesh::landingGear(layout.wheels[i].strut), entity_, hub.value_or(glm::vec3{0})));
        }
        voxelDebris_.emplace();
        emitter_ = entities_.create();
        entities_.emplace<ParticleEmitter>(emitter_, voxelDebris_->system());
        engineParticles_ = std::make_shared<ParticleSystem>(3072);
        engineEmitter_ = entities_.create();
        entities_.emplace<ParticleEmitter>(engineEmitter_, engineParticles_);
        particleRandom_.seed(entt::to_integral(entity_) + 1u);
    }
    for (std::size_t i = 0; i < parts; ++i) meshedCounts_[i] = structure_.part(i).count();
    if (simulated)
    {
        const auto boxes = structure_.colliders();
        for (const auto& box : boxes) projectileRadius_ = std::max(projectileRadius_, glm::length(box.center) + glm::length(box.halfExtents));
        physics_.attachCompound(entity_,boxes,structure_.mass(),bodyProperties);
        reset();
    }
    else structure_.updateAircraft(aircraft);
}

AircraftInstance::~AircraftInstance()
{
    for (const auto& debris : debris_) entities_.destroy(debris.entity);
    if (emitter_ != entt::null) entities_.destroy(emitter_);
    if (engineEmitter_ != entt::null) entities_.destroy(engineEmitter_);
    for (const auto model : propellerModels_) entities_.destroy(model);
    for (const auto wheel : wheels_) entities_.destroy(wheel);
    for (const auto surface : surfaces_) entities_.destroy(surface);
    for (const auto wing : stockWings_) entities_.destroy(wing);
    entities_.destroy(entity_);
}

void AircraftInstance::setVisible(bool visible)
{
    for (std::size_t i = 0; i < structure_.partCount(); ++i)
        if (auto* renderer = entities_.try_get<MeshRenderer>(partEntity(i))) renderer->visible = visible && bool(renderer->mesh);
    for (const auto wing : stockWings_)
        if (auto* renderer = entities_.try_get<MeshRenderer>(wing)) renderer->visible = visible && !voxelAirframe_;
    animate();
}

void AircraftInstance::setReplicaPose(const BodyState& body)
{
    entities_.get<Transform>(entity_) = body.transform;
    entities_.emplace_or_replace<ReplicatedVehiclePose>(entity_, body);
    gearCompression_.fill(0.0f);
    if (state().grounded)
    {
        for (std::size_t i = 0; i < state().wheelCount; ++i)
        {
            const auto hub = body.transform.position + body.transform.rotation * state().gearHubs[i];
            const auto reach = LandingGear::tireGroundReach(state(), i, body.transform.rotation);
            gearCompression_[i] = std::clamp(terrain_.heightAt(hub.x, hub.z) - hub.y + reach,
                                             0.0f, LandingGear::maxCompression);
        }
    }
    animate();
}

void AircraftInstance::restoreStructure()
{
    breakupBody_.reset();
    if (voxelDebris_) voxelDebris_->clear();
    if (engineParticles_) engineParticles_->clear();
    previousSmokeOrigin_.reset();
    smokeCredit_ = 0;
    fuelParticleCredit_.fill(0);
    fireRemaining_.fill(0);
    fireBite_.fill(0);
    flameCredit_.fill(0);
    shownBlasts_ = 0;
    roundsAboard_ = startingRounds_;
    lostRounds_ = 0;
    explosions_.clear();
    state().leakingTanks = state().burningTanks = state().detonatedBoxes = 0;
    structure_.reset();
    voxelAirframe_ = false;
    for (std::size_t i = 0; i < structure_.partCount(); ++i)
    {
        if (auto* renderer = entities_.try_get<MeshRenderer>(partEntity(i)))
        {
            renderer->mesh = originalMeshes_[i];
            renderer->visible = bool(renderer->mesh);
        }
        meshedCounts_[i] = structure_.part(i).count();
    }
    for (const auto wing : stockWings_)
        if (auto* renderer = entities_.try_get<MeshRenderer>(wing)) renderer->visible = true;
    damageRevision_ = 0;
    damageMask_.clear();
}

void AircraftInstance::resetReplica() { restoreStructure(); }

void AircraftInstance::updateVisualEffects(float seconds)
{
    if (voxelDebris_) voxelDebris_->step(seconds, terrain_);
    if (!engineParticles_ || seconds <= 0) return;
    if (!engineParticles_->particles().empty()) engineParticles_->update(seconds);
    {
        // Fireballs for new detonations (replicas learn of them from their snapshots) and flames.
        const auto& aircraft = state();
        const auto* replica = entities_.try_get<ReplicatedVehiclePose>(entity_);
        const auto body = replica ? std::optional{replica->body} : aircraft.obliterated ? breakupBody_ : std::optional{physics_.bodyState(entity_)};
        if (body)
        {
            for (std::size_t box = 0; box < AircraftLayout::maxAmmoBoxes; ++box)
                if ((aircraft.detonatedBoxes & ~shownBlasts_) & (1u << box))
                    if (const auto module = structure_.moduleOfKind(ModuleKind::ammo, box))
                    {
                        // Replicas do not know the rounds inside, so the fireball follows the box size.
                        const auto capacity = static_cast<int>(structure_.layout().modules[*module].info().value);
                        emitBlast(*body, structure_.moduleCenter(*module), 1.4f * blastRadius(capacity));
                    }
            if (!aircraft.obliterated) emitFire(*body, seconds);
        }
        shownBlasts_ = aircraft.detonatedBoxes;
    }

    constexpr float smokeThreshold = 0.60f;
    const auto& aircraft = state();
    // A wrecked engine keeps burning; only a design without engines never smokes.
    const bool missingEngine = structure_.layout().moduleCount(ModuleKind::engine) == 0;
    const float severity = std::clamp(1.0f - aircraft.integrity.engine / smokeThreshold, 0.0f, 1.0f);
    const bool visible = !aircraft.obliterated && entities_.get<MeshRenderer>(entity_).visible;
    const bool smoking = visible && !missingEngine && severity > 0;
    const bool leaking = visible && aircraft.fuelLeakLitersPerSecond() > 0;
    if (!smoking)
    {
        smokeCredit_ = 0;
        previousSmokeOrigin_.reset();
    }
    if (!leaking) fuelParticleCredit_.fill(0);
    if (!smoking && !leaking) return;

    const auto* replica = entities_.try_get<ReplicatedVehiclePose>(entity_);
    const auto body = replica ? replica->body : physics_.bodyState(entity_);
    if (leaking) emitFuelLeak(body, seconds);
    if (!smoking) return;
    const auto& pose = body.transform;
    const auto smokePoint = aircraft.thrustMount.value_or(glm::vec3{0, 0.52f, -3.15f});
    const auto origin = pose.position + pose.rotation * smokePoint;
    const float rate = 64.0f * severity;
    smokeCredit_ += rate * std::min(seconds, 0.1f);
    const auto previous = previousSmokeOrigin_.value_or(origin - body.linearVelocity * seconds);
    previousSmokeOrigin_ = origin;
    std::uniform_real_distribution<float> variation(0.0f, 1.0f);
    while (smokeCredit_ >= 1.0f)
    {
        smokeCredit_ -= 1.0f;
        // Spread puffs along the engine's path between frames.
        const float timeAgo = smokeCredit_ / rate;
        const float drift = 2.0f * variation(particleRandom_) - 1.0f;
        const float shade = std::lerp(0.42f, 0.13f, severity);
        ParticleSpawn puff;
        puff.position = glm::mix(origin, previous, timeAgo / seconds);
        puff.velocity = body.linearVelocity * 0.12f + pose.rotation * glm::vec3{drift, 0.9f, 2.0f};
        puff.position += puff.velocity * timeAgo;
        puff.acceleration = {0, 1.4f, 0};
        puff.color = {shade, shade, shade, std::lerp(0.28f, 0.78f, severity)};
        puff.radius = (0.45f + 0.30f * severity) * (0.8f + 0.4f * variation(particleRandom_));
        puff.endRadius = std::lerp(1.3f, 3.1f, severity);
        puff.lifetime = std::lerp(1.3f, 2.7f, severity);
        puff.drag = 0.55f;
        puff.fadeIn = 0.06f;
        puff.seed = 91.0f * variation(particleRandom_);
        puff.shape = ParticleShape::Cloud;
        engineParticles_->emit(puff);
    }
}

void AircraftInstance::emitFuelLeak(const BodyState& body, float seconds)
{
    constexpr float dropletsPerSecond = 48.0f;
    const auto& pose = body.transform;
    std::uniform_real_distribution<float> spread(-1.0f, 1.0f);
    const auto& modules = structure_.layout().modules;
    for (std::size_t module = 0; module < modules.size(); ++module)
    {
        const auto i = structure_.tankIndex(module);
        if (!i || !(state().leakingTanks & (1u << *i))) continue;
        const auto rotation = pose.rotation;
        // Fuel streams from under the tank.
        const auto outlet = structure_.moduleCenter(module) -
                            glm::vec3{0, 0.5f * static_cast<float>(modules[module].size().y) * AircraftBlueprint::cellSize, 0};
        const auto arm = pose.rotation * (outlet - body.centerOfMass);
        const auto origin = pose.position + pose.rotation * outlet;
        const auto velocity = body.linearVelocity + glm::cross(body.angularVelocity, arm);
        auto& credit = fuelParticleCredit_[*i];
        credit += dropletsPerSecond * std::min(seconds, 0.1f);
        while (credit >= 1.0f)
        {
            credit -= 1.0f;
            const float timeAgo = credit / dropletsPerSecond;
            ParticleSpawn drop;
            drop.velocity = velocity + rotation * glm::vec3{1.2f * spread(particleRandom_), -2.6f, 3.0f};
            drop.position = origin + (drop.velocity - velocity) * timeAgo;
            drop.color = {0.43f, 0.79f, 0.97f, 0.9f};
            drop.radius = 0.09f + 0.035f * spread(particleRandom_);
            drop.endRadius = 0.025f;
            drop.lifetime = 0.85f + 0.15f * spread(particleRandom_);
            drop.drag = 1.8f;
            engineParticles_->emit(drop);
        }
    }
}

std::span<const std::uint8_t> AircraftInstance::damageMask() const
{
    if (damageMask_.empty()) damageMask_ = structure_.damageMask();
    return damageMask_;
}

bool AircraftInstance::applyReplicaDamage(std::span<const std::uint8_t> mask, const BodyState& body, bool emitDebris)
{
    std::vector<AircraftVoxel> chips;
    if (!structure_.applyDamageMask(mask, chips)) return false;
    damageMask_.clear();
    refreshDamageMeshes();
    if (state().obliterated) setVisible(false);
    if (emitDebris && voxelDebris_ && !chips.empty())
    {
        glm::vec3 center{0};
        for (const auto& chip : chips) center += chip.center;
        center = body.transform.position + body.transform.rotation * (center / static_cast<float>(chips.size()));
        voxelDebris_->emit(chips, body, {center, {0,1,0}, 12.0f, body.linearVelocity}, rotations(), structure_.pivots());
    }
    return true;
}

void AircraftInstance::reset()
{
    const auto pose=transform();
    auto position=pose.position;
    position.y=terrain_.heightAt(position.x,position.z)+380;
    auto& aircraft=state();
    const auto aim=aircraft.steeringDirection(pose.rotation);
    const float heading=std::atan2(aim.x,-aim.z);
    for (const auto& debris : debris_) entities_.destroy(debris.entity);
    debris_.clear();
    restoreStructure();
    const bool needsBody = aircraft.obliterated;
    aircraft=Aircraft{};
    aircraft.fuelLiters = startingFuelLiters_;
    structure_.updateAircraft(aircraft);
    if (needsBody) physics_.attachCompound(entity_,structure_.colliders(),aircraft.currentMass,bodyProperties);
    else physics_.replaceCompound(entity_,structure_.colliders(),aircraft.currentMass);
    if (aircraft.fuelLiters.value_or(1.0) == 0.0) aircraft.enginePower = 0.0f;
    aircraft.aim=directionFromAngles(heading,0);
    const auto yaw=glm::angleAxis(-heading,glm::vec3{0,1,0});
    const auto trim=glm::angleAxis(glm::radians(1.8f),glm::vec3{1,0,0});
    Transform spawn{position, yaw * trim};
    float speed = 55.0f;
    const auto hubs = std::span(aircraft.gearHubs).first(aircraft.wheelCount);
    if (runwayStart_ && terrain_.hasAirfield() && !hubs.empty())
    {
        // Craters persist after a restart. Find an intact spot with runway ahead.
        for (float z = Airfield::startZ; z > Airfield::southEnd - 200.0f; z -= 8.0f)
        {
            if (std::ranges::any_of(hubs, [&](const auto& hub) {
                return terrain_.heightAt(Airfield::centerX + hub.x, z + hub.z) != Airfield::elevation;
            })) continue;
            float contactY = hubs[0].y - LandingGear::tireGroundReach(aircraft, 0, neutralPartRotation);
            for (std::size_t i = 1; i < hubs.size(); ++i)
                contactY = std::min(contactY, hubs[i].y - LandingGear::tireGroundReach(aircraft, i, neutralPartRotation));
            spawn = {{Airfield::centerX, Airfield::elevation - contactY - 0.07f, z}};
            speed = 0.0f;
            aircraft.aim = {0, 0, -1};
            aircraft.throttle = aircraft.enginePower = 0.0f;
            aircraft.grounded = true;
            break;
        }
    }
    gearCompression_.fill(aircraft.grounded ? 0.07f : 0.0f);
    physics_.resetBody(entity_,spawn,aircraft.aim*speed,glm::vec3{0});
    crushing_=true; setCrushing(false);
    crush_.rebuild(structure_);
    impact_.reset();
    structureDirty_=colliderDirty_=false;
    aircraft.telemetry.airspeed=speed;
    aircraft.telemetry.track=aircraft.aim;
    animate();
}

std::vector<glm::quat> AircraftInstance::rotations() const
{
    return structure_.rotations(state().surfaces);
}

void AircraftInstance::setCrushing(bool crushing)
{
    if (crushing==crushing_) return;
    crushing_=crushing;
    // Metal on ground: no rebound, moderate sliding friction. While the structure
    // yields, the rigid contact is replaced by the crush solver's impulses.
    physics_.setStaticContactResponse(entity_,{.friction=AircraftCrush::contactFriction,.restitution=0,.sensor=crushing,
        .rigidClosingSpeedLimit=AircraftCrush::rigidClosingSpeedLimit});
}

void AircraftInstance::crash(const StaticImpact& impact)
{
    if (state().obliterated) return;
    const auto body=physics_.bodyState(entity_);
    const auto local=glm::conjugate(body.transform.rotation)*(impact.point-body.transform.position);
    std::vector<glm::vec3> points(structure_.partCount());
    for (std::size_t i=0; i<points.size(); ++i)
        points[i]=structure_.pivots()[i]+glm::conjugate(structure_.controlRotation(i, state().surfaces))*(local-structure_.pivots()[i]);
    const float radius=std::clamp(0.16f+impact.closingSpeed*0.018f,0.22f,1.65f);
    if (!structure_.cutSphere(points,radius)) return;
    impact_=impact;
    structureDirty_=colliderDirty_=true;
    commitDamage();
}

std::optional<VoxelHit> AircraftInstance::traceProjectile(glm::vec3 start, glm::vec3 end,
    const BodyState& previous, const BodyState& current) const
{
    if (state().obliterated) return std::nullopt;
    const auto a = glm::conjugate(previous.transform.rotation) * (start-previous.transform.position);
    const auto b = glm::conjugate(current.transform.rotation) * (end-current.transform.position);
    std::optional<VoxelHit> nearest;
    const auto parts = rotations();
    for (std::size_t i = 0; i < parts.size(); ++i)
    {
        const auto hinge = structure_.pivots()[i];
        auto hit = structure_.part(i).trace(hinge+glm::conjugate(parts[i])*(a-hinge),
                                             hinge+glm::conjugate(parts[i])*(b-hinge));
        if (!hit || (nearest && hit->fraction >= nearest->fraction)) continue;
        hit->normal = current.transform.rotation * parts[i] * hit->normal;
        nearest = hit;
    }
    return nearest;
}

void AircraftInstance::projectileImpact(glm::vec3 point, glm::vec3 normal, glm::vec3 velocity, float mass, float cutRadius)
{
    auto& aircraft = state();
    if (aircraft.obliterated) return;
    const auto body = physics_.bodyState(entity_);
    const auto centerOfMass = body.transform.position+body.transform.rotation*body.centerOfMass;
    const auto relative = velocity-body.linearVelocity-glm::cross(body.angularVelocity,point-centerOfMass);
    const float energy = 0.5f*mass*glm::dot(relative,relative);
    // Small arms chip a local volume. Higher-energy ammunition can use the same
    // path with a larger profile; repeated cuts can sever spars or control surfaces.
    const float radius = std::clamp(cutRadius*std::sqrt(energy/2888.0f),0.06f,0.65f);
    const auto inverse = glm::conjugate(body.transform.rotation);
    const auto local = inverse * (point - body.transform.position);
    // Recover the contacted module at the swept hit point, even when the cut misses voxel centers.
    const auto offset = inverse * normal * 0.002f;
    const auto& frame = structure_.part(0);
    const auto frameHit = frame.trace(local + offset, local - offset);
    std::vector<AircraftVoxel> touched;
    if (frameHit) touched.push_back({frame.center(frameHit->cell), frame.get(frameHit->cell), 0});
    const auto parts = rotations();
    const auto chips = cutVoxels(local,radius,parts);
    touched.insert(touched.end(), chips.begin(), chips.end());
    damageModules(touched, DamageSource::projectile, body);
    if (chips.empty()) return;
    // Absorb the round's relative momentum at the impact point, including torque.
    const auto properties = physics_.massProperties(entity_);
    const auto impulse = relative*mass;
    physics_.setVelocity(entity_,body.linearVelocity+impulse*properties.inverseMass,
        body.angularVelocity+properties.inverseInertia*glm::cross(point-centerOfMass,impulse));
    if (voxelDebris_) voxelDebris_->emit(chips,body,{point,normal,12,relative*0.015f},parts, structure_.pivots());
}

bool AircraftInstance::collisionImpact(glm::vec3 localPoint, glm::vec3 normal, float closingSpeed, float energy)
{
    constexpr float damageThreshold = 4000.0f;
    if (state().obliterated || energy < damageThreshold) return false;
    // Scale the volume of the cut with the energy absorbed by this airframe.
    const float radius = std::min(0.45f * std::cbrt(energy / 12000.0f), 2.5f);
    // Compound colliders hold the surfaces at their neutral pose.
    const auto colliderRotations = structure_.rotations({});
    const auto chips = cutVoxels(localPoint,radius,colliderRotations);
    if (chips.empty()) return false;
    if (voxelDebris_)
    {
        const auto body = physics_.bodyState(entity_);
        const auto point = body.transform.position + body.transform.rotation * localPoint;
        voxelDebris_->emit(chips,body,{point,normal,closingSpeed,body.linearVelocity},rotations(), structure_.pivots());
    }
    return true;
}

std::vector<AircraftVoxel> AircraftInstance::cutVoxels(glm::vec3 localPoint, float radius,
                                                      std::span<const glm::quat> parts)
{
    std::vector<AircraftVoxel> chips;
    for (std::size_t i = 0; i < parts.size(); ++i)
    {
        const auto hinge = structure_.pivots()[i];
        const auto p = hinge+glm::conjugate(parts[i])*(localPoint-hinge);
        const auto& grid = structure_.part(i);
        const auto low = glm::max(glm::ivec3{0},glm::ivec3{glm::floor((p-glm::vec3{radius}-grid.origin())/grid.cellSize())});
        const auto high = glm::min(grid.size()-1,glm::ivec3{glm::floor((p+glm::vec3{radius}-grid.origin())/grid.cellSize())});
        for (int z=low.z; z<=high.z; ++z) for (int y=low.y; y<=high.y; ++y) for (int x=low.x; x<=high.x; ++x)
        {
            const glm::ivec3 cell{x,y,z};
            const auto center = grid.center(cell);
            const auto material = grid.get(cell);
            if (!material || glm::distance(center,p)>radius) continue;
            if (structure_.remove(i,cell)) chips.push_back({center,material,i});
        }
    }
    if (!chips.empty()) structureDirty_ = colliderDirty_ = true;
    return chips;
}

void AircraftInstance::stepMovement(float seconds)
{
    updateFire(seconds);
    stepAircraft(physics_, entity_, state(), seconds);
}

int AircraftInstance::boxRounds(std::size_t module) const
{
    const auto box = structure_.boxIndex(module);
    const auto& aircraft = state();
    if (!box || (aircraft.detonatedBoxes & (1u << *box))) return 0;
    float capacity = 0, total = 0;
    const auto& modules = structure_.layout().modules;
    for (std::size_t i = 0; i < modules.size(); ++i)
        if (const auto other = structure_.boxIndex(i); other && !(aircraft.detonatedBoxes & (1u << *other)))
        {
            total += modules[i].info().value;
            if (i == module) capacity = modules[i].info().value;
        }
    return total > 0 ? static_cast<int>(std::lround(static_cast<float>(roundsAboard_) * capacity / total)) : 0;
}

void AircraftInstance::damageModules(std::span<const AircraftVoxel> chips, DamageSource source, const BodyState& body)
{
    auto& aircraft = state();
    if (aircraft.obliterated) return;
    std::uint8_t tanks = 0;
    std::vector<std::size_t> boxes;
    for (const auto& chip : chips)
    {
        const auto module = structure_.moduleAt(chip);
        if (!module) continue;
        if (const auto tank = structure_.tankIndex(*module)) tanks |= static_cast<std::uint8_t>(1u << *tank);
        if (const auto box = structure_.boxIndex(*module);
            box && !(aircraft.detonatedBoxes & (1u << *box)) && std::ranges::find(boxes, *module) == boxes.end())
            boxes.push_back(*module);
    }
    if (aircraft.fuelLiters.value_or(0.0) > 0.0)
        for (std::size_t tank = 0; tank < AircraftLayout::maxTanks; ++tank)
        {
            if (!(tanks & (1u << tank))) continue;
            aircraft.leakingTanks |= static_cast<std::uint8_t>(1u << tank);
            // Blasts and fire always light a punctured tank; a round only sometimes does.
            std::uniform_real_distribution<float> roll(0.0f, 1.0f);
            if (source != DamageSource::projectile || roll(damageRandom_) < fireChance) ignite(tank);
        }
    for (const auto module : boxes) detonate(module, source, body);
}

void AircraftInstance::ignite(std::size_t tank)
{
    auto& aircraft = state();
    const auto bit = static_cast<std::uint8_t>(1u << tank);
    if (aircraft.burningTanks & bit) return;
    aircraft.burningTanks |= bit;
    aircraft.leakingTanks |= bit;
    std::uniform_real_distribution<float> duration(10.0f, 22.0f);
    fireRemaining_[tank] = duration(damageRandom_);
    fireBite_[tank] = 0;
}

void AircraftInstance::detonate(std::size_t module, DamageSource source, const BodyState& body)
{
    auto& aircraft = state();
    const auto box = *structure_.boxIndex(module);
    const auto bit = static_cast<std::uint8_t>(1u << box);
    if (aircraft.detonatedBoxes & bit) return;
    // An empty box only takes the hit.
    const int rounds = boxRounds(module);
    if (rounds <= 0) return;
    std::uniform_real_distribution<float> roll(0.0f, 1.0f);
    const float capacity = structure_.layout().modules[module].info().value;
    if (source == DamageSource::projectile && roll(damageRandom_) >= detonationChance(rounds, capacity)) return;
    aircraft.detonatedBoxes |= bit;
    roundsAboard_ -= rounds;
    lostRounds_ += rounds;
    const auto center = structure_.moduleCenter(module);
    const float radius = blastRadius(rounds);
    explosions_.push_back({body.transform.position + body.transform.rotation * center, body.transform.rotation * glm::vec3{0, 1, 0},
                           radius, body.linearVelocity});
    const auto chips = cutVoxels(center, radius, rotations());
    if (voxelDebris_ && !chips.empty())
    {
        const auto point = body.transform.position + body.transform.rotation * center;
        voxelDebris_->emit(chips, body, {point, body.transform.rotation * glm::vec3{0, 1, 0}, 30.0f, body.linearVelocity},
                           rotations(), structure_.pivots());
    }
    damageModules(chips, DamageSource::explosion, body);
}

void AircraftInstance::updateFire(float seconds)
{
    auto& aircraft = state();
    if (!aircraft.burningTanks || aircraft.obliterated) return;
    const auto body = physics_.bodyState(entity_);
    std::uniform_real_distribution<float> spread(-0.5f, 0.5f);
    for (std::size_t tank = 0; tank < AircraftLayout::maxTanks; ++tank)
    {
        const auto bit = static_cast<std::uint8_t>(1u << tank);
        if (!(aircraft.burningTanks & bit)) continue;
        const auto module = structure_.moduleOfKind(ModuleKind::fuel, tank);
        fireRemaining_[tank] -= seconds;
        if (!module || fireRemaining_[tank] <= 0 || aircraft.fuelLiters.value_or(0.0) <= 0.0 || structure_.moduleHealth(*module) <= 0)
        {
            aircraft.burningTanks &= static_cast<std::uint8_t>(~bit);
            continue;
        }
        // The fire eats into the tank and the structure just around it.
        const auto reach = glm::vec3(structure_.layout().modules[*module].size()) * AircraftBlueprint::cellSize + glm::vec3{0.4f};
        for (fireBite_[tank] += seconds; fireBite_[tank] >= fireBiteInterval && !aircraft.obliterated; fireBite_[tank] -= fireBiteInterval)
        {
            const auto point = structure_.moduleCenter(*module) + glm::vec3{spread(damageRandom_), spread(damageRandom_), spread(damageRandom_)} * reach;
            const auto chips = cutVoxels(point, fireBiteRadius, rotations());
            damageModules(chips, DamageSource::fire, body);
        }
    }
}

void AircraftInstance::emitFire(const BodyState& body, float seconds)
{
    constexpr float flamesPerSecond = 70.0f;
    const auto& pose = body.transform;
    std::uniform_real_distribution<float> unit(0.0f, 1.0f);
    for (std::size_t tank = 0; tank < AircraftLayout::maxTanks; ++tank)
    {
        if (!(state().burningTanks & (1u << tank))) continue;
        const auto module = structure_.moduleOfKind(ModuleKind::fuel, tank);
        if (!module) continue;
        const auto extent = glm::vec3(structure_.layout().modules[*module].size()) * AircraftBlueprint::cellSize;
        const auto center = structure_.moduleCenter(*module);
        auto& credit = flameCredit_[tank];
        credit += flamesPerSecond * std::min(seconds, 0.1f);
        while (credit >= 1.0f)
        {
            credit -= 1.0f;
            const glm::vec3 offset{unit(particleRandom_) - 0.5f, 0.5f * unit(particleRandom_), unit(particleRandom_) - 0.5f};
            const auto local = center + offset * extent;
            const auto arm = pose.rotation * (local - body.centerOfMass);
            const bool smoke = unit(particleRandom_) < 0.3f;
            ParticleSpawn puff;
            puff.position = pose.position + pose.rotation * local;
            // Flames trail in the airflow and rise once they fall behind.
            puff.velocity = body.linearVelocity * (smoke ? 0.15f : 0.75f) + glm::cross(body.angularVelocity, arm) +
                            glm::vec3{0, smoke ? 1.2f : 2.0f, 0};
            puff.acceleration = {0, smoke ? 1.0f : 3.0f, 0};
            const float heat = unit(particleRandom_);
            puff.color = smoke ? glm::vec4{0.10f, 0.09f, 0.09f, 0.7f} : glm::vec4{1.0f, 0.45f + 0.4f * heat, 0.12f * heat, 0.95f};
            puff.radius = smoke ? 0.4f : 0.18f + 0.12f * heat;
            puff.endRadius = smoke ? 2.4f : 0.55f;
            puff.lifetime = smoke ? 2.4f : 0.35f + 0.25f * heat;
            puff.drag = smoke ? 0.6f : 1.4f;
            puff.fadeIn = 0.03f;
            puff.seed = 97.0f * unit(particleRandom_);
            puff.shape = ParticleShape::Cloud;
            engineParticles_->emit(puff);
        }
    }
}

void AircraftInstance::emitBlast(const BodyState& body, glm::vec3 local, float radius)
{
    const auto& pose = body.transform;
    const auto center = pose.position + pose.rotation * local;
    std::uniform_real_distribution<float> unit(-1.0f, 1.0f);
    for (int i = 0; i < 120; ++i)
    {
        glm::vec3 direction{unit(particleRandom_), unit(particleRandom_), unit(particleRandom_)};
        direction = glm::length(direction) > 1e-3f ? glm::normalize(direction) : glm::vec3{0, 1, 0};
        const bool smoke = i >= 80;
        ParticleSpawn puff;
        puff.position = center + direction * radius * 0.3f;
        puff.velocity = body.linearVelocity * 0.6f + direction * radius * (smoke ? 3.0f : 9.0f);
        puff.acceleration = {0, smoke ? 0.8f : 1.5f, 0};
        const float heat = 0.5f + 0.5f * unit(particleRandom_);
        puff.color = smoke ? glm::vec4{0.13f, 0.12f, 0.11f, 0.85f} : glm::vec4{1.0f, 0.55f + 0.4f * heat, 0.15f * heat, 1.0f};
        puff.radius = radius * (smoke ? 0.5f : 0.35f);
        puff.endRadius = radius * (smoke ? 2.6f : 1.2f);
        puff.lifetime = smoke ? 3.0f : 0.45f + 0.3f * heat;
        puff.drag = smoke ? 1.2f : 2.5f;
        puff.seed = 53.0f * (unit(particleRandom_) + 1.0f);
        puff.shape = ParticleShape::Cloud;
        engineParticles_->emit(puff);
    }
}

void AircraftInstance::beforeStep(float seconds, const TerrainCollision* collision)
{
    auto& aircraft = state();
    if (aircraft.obliterated) return;
    const auto body=physics_.bodyState(entity_);
    const auto gear = LandingGear::calculate(terrain_, body, aircraft);
    gearCompression_ = gear.compression;
    if (aircraft.grounded)
    {
        physics_.applyForceAndTorque(entity_, gear.force, gear.torque);
        const auto up = body.transform.rotation * glm::vec3{0, 1, 0};
        aircraft.telemetry.loadFactor += glm::dot(gear.force, up) / (aircraft.currentMass * 9.81f);
    }
    FrameTrace::Scope timing(FrameTrace::AircraftCrush);
    constexpr glm::vec3 reach{12.0f};
    const bool stale=collision && collision->stale(body.transform.position-reach,body.transform.position+reach);
    auto step=crush_.predict(body,physics_.massProperties(entity_),seconds,stale);
    if (step.contact && aircraft.installedGear && (aircraft.failedGear & aircraft.installedGear) == aircraft.installedGear)
    {
        aircraft.crashed = true;
        aircraft.throttle = 0.0f;
    }
    // The rigid solver needs the current shape whenever it, not the crush model, holds the contact.
    if (step.contact && !step.crushing && colliderDirty_) syncCollider();
    setCrushing(step.crushing);
    if (step.crushing) physics_.setVelocity(entity_,step.linearVelocity,step.angularVelocity);
    if (step.impact && (!impact_ || step.impact->closingSpeed>impact_->closingSpeed)) impact_=step.impact;
    if (!step.worn.empty()) removeVoxels(step.worn,body);
}

void AircraftInstance::afterStep()
{
    if (state().obliterated || !crushing_) return;
    FrameTrace::Scope timing(FrameTrace::AircraftCrush);
    const auto body=physics_.bodyState(entity_);
    const auto crushed=crush_.crushed(body);
    if (!crushed.empty()) removeVoxels(crushed,body);
}

void AircraftInstance::removeVoxels(std::span<const std::size_t> indices, const BodyState& body)
{
    std::vector<AircraftVoxel> chips;
    chips.reserve(indices.size());
    glm::vec3 centroid{0};
    for (const auto index : indices)
    {
        const auto& voxel=crush_.voxel(index);
        if (structure_.remove(voxel.part,voxel.cell))
        {
            chips.push_back({voxel.center,voxel.material,voxel.part});
            centroid+=voxel.restCenter;
        }
        crush_.kill(index);
    }
    if (chips.empty()) return;
    structureDirty_=colliderDirty_=true;
    centroid=body.transform.position+body.transform.rotation*(centroid/static_cast<float>(chips.size()));
    const float speed=glm::length(body.linearVelocity);
    // Crushed material is pushed back out of the ground along the contact normal.
    const auto impact=impact_ ? StaticImpact{centroid,impact_->normal,impact_->closingSpeed,impact_->velocity}
                              : StaticImpact{centroid,{0,1,0},std::min(speed,20.0f),body.linearVelocity};
    if (voxelDebris_) voxelDebris_->emit(chips,body,impact,rotations(), structure_.pivots(),true);
}

void AircraftInstance::syncCollider()
{
    colliderDirty_=false;
    if (!structure_.count()) return;
    auto& aircraft = state();
    const float dryMass = std::max(1.0f, structure_.mass());
    const auto bodyMass = static_cast<float>(dryMass + aircraft.fuelMass());
    physics_.replaceCompound(entity_, structure_.colliders(), bodyMass);
    if (aircraft.fuelLiters)
    {
        aircraft.aero.mass = dryMass;
        aircraft.currentMass = bodyMass;
    }
}

void AircraftInstance::commitDamage()
{
    if (state().obliterated || !structureDirty_) return;
    FrameTrace::Scope timing(FrameTrace::Damage);
    structureDirty_=false;
    ++damageRevision_;
    damageMask_.clear();
    const auto body=physics_.bodyState(entity_);
    auto fragments=structure_.separate();
    if (structure_.count()<minimumIntactVoxels)
    {
        obliterate(body,std::move(fragments));
        return;
    }
    spawnFragments(fragments,body);
    auto& aircraft=state();
    const bool alreadyCrashed = aircraft.crashed;
    structure_.updateAircraft(aircraft);
    aircraft.crashed |= alreadyCrashed;
    syncCollider();
    refreshDamageMeshes();
    crush_.rebuild(structure_);
    animate();
}

void AircraftInstance::refreshDamageMeshes()
{
    for (std::size_t i=0; i<structure_.partCount(); ++i)
    {
        const auto count=structure_.part(i).count();
        if (count==meshedCounts_[i]) continue;
        meshedCounts_[i]=count;
        if (i == 0 && !voxelAirframe_)
        {
            // The smooth stock airframe and wings give way to the voxels that remain.
            voxelAirframe_ = true;
            for (const auto wing : stockWings_)
                if (auto* renderer = entities_.try_get<MeshRenderer>(wing)) renderer->visible = false;
        }
        if (auto* renderer = entities_.try_get<MeshRenderer>(partEntity(i)))
        {
            renderer->visible = count != 0;
            if (renderer->visible) renderer->mesh = AirplaneMesh::uploadVoxels(structure_.part(i),-structure_.pivots()[i]);
        }
    }
}

void AircraftInstance::spawnFragments(std::vector<AircraftFragment>& fragments, const BodyState& body)
{
    if (fragments.empty()) return;
    const auto* renderer = entities_.try_get<MeshRenderer>(entity_);
    const auto material = renderer ? renderer->material : nullptr;
    const auto& aircraft=state();
    // Limit construction work too: a pool limit alone still allows thousands of
    // fragments to be created and immediately evicted during one commit.
    std::ranges::sort(fragments,[](const auto& a,const auto& b) { return a.voxels.count()>b.voxels.count(); });
    std::size_t created=0;
    std::vector<AircraftVoxel> chips;
    for (const auto& fragment : fragments)
    {
        const auto count=fragment.voxels.count();
        if (count<4 || created==maxRigidFragmentsPerCommit)
        {
            if (!voxelDebris_) continue;
            const auto size=fragment.voxels.size();
            for (int z=0; z<size.z; ++z) for (int y=0; y<size.y; ++y) for (int x=0; x<size.x; ++x)
                if (const auto voxel=fragment.voxels.get({x,y,z})) chips.push_back({fragment.voxels.center({x,y,z}),voxel,fragment.part});
            continue;
        }
        if (debris_.size()==maxRigidDebris)
        {
            entities_.destroy(debris_.front().entity);
            debris_.erase(debris_.begin());
        }
        const auto half=glm::vec3{fragment.voxels.size()}*(fragment.voxels.cellSize()*0.5f);
        const auto center=fragment.voxels.origin()+half;
        const auto rotation=structure_.controlRotation(fragment.part, aircraft.surfaces);
        const auto hinge=structure_.pivots()[fragment.part];
        const auto localCenter=hinge+rotation*(center-hinge);
        const auto worldCenter=body.transform.position+body.transform.rotation*localCenter;
        const auto orientation=body.transform.rotation*rotation;
        const auto e=entities_.create();
        entities_.emplace<Transform>(e,Transform{worldCenter,orientation});
        if (material) entities_.emplace<MeshRenderer>(e,AirplaneMesh::uploadVoxels(fragment.voxels,-center),material);
        float mass=0;
        const auto extent=fragment.voxels.size();
        for (int z=0; z<extent.z; ++z) for (int y=0; y<extent.y; ++y) for (int x=0; x<extent.x; ++x)
            if (const auto voxel=fragment.voxels.get({x,y,z})) mass+=voxelInfo(voxel).mass;
        // A compound of merged voxel boxes keeps a torn wing shaped like a wing, so it
        // tumbles and slides instead of rolling like a crate.
        physics_.attachCompound(e,fragment.voxels.boxes(voxelDensities(),-center),mass,{.friction=0.6f,.restitution=0,.damping=0.04f});
        const auto offset=worldCenter-(body.transform.position+body.transform.rotation*body.centerOfMass);
        physics_.resetBody(e,{worldCenter,orientation},body.linearVelocity+glm::cross(body.angularVelocity,offset),body.angularVelocity);
        debris_.push_back({e,16});
        ++created;
    }
    if (voxelDebris_ && !chips.empty())
    {
        const float speed=glm::length(body.linearVelocity);
        const StaticImpact impact=impact_ ? *impact_ : StaticImpact{body.transform.position,{0,1,0},std::min(speed,20.0f),body.linearVelocity};
        voxelDebris_->emit(chips,body,impact,rotations(), structure_.pivots(),impact_.has_value());
    }
}

void AircraftInstance::obliterate(const BodyState& body, std::vector<AircraftFragment> fragments)
{
    breakupBody_=body;
    // The aircraft breaks apart: large pieces (tail, wings, cabin) stay rigid wreckage,
    // only small leftovers are scattered as voxels.
    spawnFragments(fragments,body);
    const auto voxels=structure_.obliterate();
    const float speed=glm::length(body.linearVelocity);
    const StaticImpact impact=impact_ ? *impact_ : StaticImpact{body.transform.position,{0,1,0},std::min(speed,20.0f),body.linearVelocity};
    if (voxelDebris_) voxelDebris_->emit(voxels,body,impact,rotations(), structure_.pivots(),impact_.has_value());
    // Too little structure is left to be a rigid body: no collider or aerodynamics remain.
    entities_.get<Transform>(entity_)=body.transform;
    physics_.detachBody(entity_);
    crushing_=false;
    auto& aircraft=state();
    aircraft.crashed=aircraft.obliterated=true;
    aircraft.currentMass=0;
    aircraft.enginePower=aircraft.throttle=0;
    aircraft.manualPitch=aircraft.manualRoll=aircraft.manualYaw=0;
    aircraft.recovering=false;
    aircraft.grounded=aircraft.wheelBrake=false;
    aircraft.surfaces={};
    aircraft.integrity.wings={0,0};
    aircraft.integrity.airframe=aircraft.integrity.engine=0;
    for (auto& engine : aircraft.aero.engines) engine.health=0;
    setVisible(false);
    animate();
}

void AircraftInstance::updateDebris(float seconds)
{
    std::erase_if(debris_,[&](Debris& debris) {
        debris.remaining-=seconds;
        if (debris.remaining>0) return false;
        entities_.destroy(debris.entity);
        return true;
    });
}

void AircraftInstance::animate()
{
    for (std::size_t i=0; i<surfaces_.size(); ++i)
        entities_.get<Transform>(surfaces_[i]).rotation=structure_.controlRotation(i + 1, state().surfaces);
    const auto* root = entities_.try_get<MeshRenderer>(entity_);
    if (!root) return;
    const auto& aircraft = state();
    const bool shown = !aircraft.obliterated && (root->visible ||
        (!stockWings_.empty() && entities_.get<MeshRenderer>(stockWings_[0]).visible));
    for (std::size_t i = 0; i < propellerModels_.size(); ++i)
    {
        const bool attached = i < aircraft.aero.engines.size() && aircraft.aero.engines[i].health > 0;
        entities_.get<MeshRenderer>(propellerModels_[i]).visible = shown && attached;
    }
    const float steering = LandingGear::steeringAngle(aircraft.manualYaw, aircraft.telemetry.airspeed);
    for (std::size_t i = 0; i < wheels_.size(); ++i)
    {
        auto& wheel = entities_.get<Transform>(wheels_[i]);
        wheel.position = aircraft.gearHubs[i] + glm::vec3{0, gearCompression_[i], 0};
        wheel.rotation = LandingGear::wheelRotation(aircraft, i, steering);
        entities_.get<MeshRenderer>(wheels_[i]).visible = shown && !(aircraft.failedGear & (1u << i));
    }
}
