#include "flight_world.h"

#include <algorithm>
#include <glm/geometric.hpp>
#include <glm/gtc/matrix_transform.hpp>
#include "aircraft_blueprint.h"
#include "aircraft_weapon.h"
#include "airplane_mesh.h"
#include "rendering/material.h"
#include "world/world_assets.h"

namespace { constexpr float cubeHalfSize = 4.0f; }

FlightWorld::FlightWorld(entt::registry& entities, WorldMode mode, bool runwayStart,
                         const AircraftBlueprint* blueprint)
    : World(entities, mode, 42617u, true),
      material_(mode == WorldMode::dedicated ? nullptr : createVertexColorMaterial())
{
    if (mode == WorldMode::dedicated) return;

    const auto* design = mode == WorldMode::offline ? blueprint : nullptr;
    auto instance = std::make_unique<AircraftInstance>(entities, physics(), terrain(), material_,
                                                       mode != WorldMode::client, runwayStart, design);
    aircraft_ = instance.get();
    auto weapon = aircraftWeapon;
    if (design)
    {
        const auto& loadout = design->layout().loadout;
        const auto capacity = design->loadoutCapacity();
        weapon = aircraftAmmoPresets.at(static_cast<std::size_t>(loadout.ammo)).weapon;
        weapon.carriedRounds = capacity.loadedRounds(loadout);
        weapon.ammunition = std::min(weapon.ammunition, *weapon.carriedRounds);
    }
    addVehicle(std::move(instance), weapon);
    if (mode != WorldMode::offline)
    {
        entities.emplace<PlayerAircraft>(aircraft().entity());
        if (mode == WorldMode::client)
        {
            const auto altitude = terrain().heightAt(0, 0) + 380.0f;
            aircraft().setReplicaPose({{{0, altitude, 0}}, glm::vec3{0}, glm::vec3{0}});
            aircraft().setVisible(false);
        }
        return;
    }

    if (!aircraft().structure().layout().pylons.empty())
    {
        pylonMesh_ = AirplaneMesh::pylon();
        for (std::size_t i = 1; i < bombMeshes_.size(); ++i)
            bombMeshes_[i] = AirplaneMesh::bomb(static_cast<BombType>(i));
        resetBombs();
    }

    cube_ = entities.create();
    entities.emplace<Transform>(cube_);
    entities.emplace<MeshRenderer>(cube_, createPhysicsCube(cubeHalfSize), material_);
    physics().attachBox(cube_, glm::vec3{cubeHalfSize}, 12.0f);
}

FlightWorld::~FlightWorld()
{
    if (cube_ != entt::null) entities().destroy(cube_);
}

std::shared_ptr<Material> FlightWorld::remoteAircraftMaterial() const
{
    if (!material_) return nullptr;
    auto material = std::make_shared<Material>(*material_);
    material->tint = {0.60f, 0.85f, 1.0f};
    return material;
}

AircraftInstance& FlightWorld::addPeerAircraft(std::uint32_t id, unsigned int spawnSlot, bool player)
{
    const bool simulated = mode() != WorldMode::client;
    auto instance = std::make_unique<AircraftInstance>(entities(), physics(), terrain(), remoteAircraftMaterial(), simulated);
    auto& aircraft = *instance;
    if (player) entities().emplace<PlayerAircraft>(aircraft.entity());
    if (simulated)
    {
        auto body = physics().bodyState(aircraft.entity());
        const auto heading = aircraft.state().aim;
        const auto right = glm::cross(heading, glm::vec3{0, 1, 0});
        body.transform.position = heading * (80.0f * spawnSlot) + right * (spawnSlot % 2 ? 35.0f : -35.0f);
        auto& position = body.transform.position;
        position.y = terrain().heightAt(position.x, position.z) + 380.0f;
        physics().resetBody(aircraft.entity(), body.transform, body.linearVelocity, body.angularVelocity);
    }
    else aircraft.setVisible(false);

    auto [peer, inserted] = peers_.try_emplace(id, nullptr);
    try
    {
        addVehicle(std::move(instance), simulated ? std::optional{aircraftWeapon} : std::nullopt);
    }
    catch (...)
    {
        if (inserted) peers_.erase(peer);
        throw;
    }
    if (!inserted) removeVehicle(peer->second->entity());
    peer->second = &aircraft;
    return aircraft;
}

void FlightWorld::removePeerAircraft(std::uint32_t id)
{
    const auto peer = peers_.find(id);
    if (peer == peers_.end()) return;
    removeVehicle(peer->second->entity());
    peers_.erase(peer);
}

void FlightWorld::resetAircraft()
{
    aircraft().reset();
    weapons().reset();
    resetBombs();
}

void FlightWorld::resetBombs()
{
    pylonLoads_.fill(BombType::empty);
    fallingBombs_.clear();
    bombSelection_ = BombType::light;
    if (!hasPylons()) return;
    const auto& pylons = aircraft().structure().layout().pylons;
    for (std::size_t i = 0; i < pylons.size(); ++i) pylonLoads_[i] = pylons[i].bomb;
}

int FlightWorld::bombsAboard() const
{
    if (!hasPylons()) return 0;
    int total = 0;
    const auto& structure = aircraft().structure();
    for (std::size_t i = 0; i < structure.layout().pylons.size(); ++i)
        total += pylonLoads_[i] != BombType::empty && structure.pylonPosition(i).has_value();
    return total;
}

std::optional<std::size_t> FlightWorld::nextBomb() const
{
    if (!hasPylons() || !aircraft().canFire()) return std::nullopt;
    const auto& structure = aircraft().structure();
    std::optional<std::size_t> first;
    for (std::size_t i = 0; i < structure.layout().pylons.size(); ++i)
    {
        if (pylonLoads_[i] == BombType::empty || !structure.pylonPosition(i)) continue;
        if (pylonLoads_[i] == bombSelection_) return i;
        if (!first) first = i;
    }
    return first;
}

BombType FlightWorld::selectedBomb() const
{
    if (const auto i = nextBomb()) return pylonLoads_[*i];
    return BombType::empty;
}

void FlightWorld::cycleBomb()
{
    const auto selected = selectedBomb();
    if (selected == BombType::empty) return;
    const auto& structure = aircraft().structure();
    constexpr int count = static_cast<int>(BombType::count) - 1;
    for (int offset = 1; offset < count; ++offset)
    {
        const auto candidate = static_cast<BombType>(1 + (static_cast<int>(selected) - 1 + offset) % count);
        for (std::size_t i = 0; i < structure.layout().pylons.size(); ++i)
            if (pylonLoads_[i] == candidate && structure.pylonPosition(i))
            {
                bombSelection_ = candidate;
                return;
            }
    }
}

bool FlightWorld::releaseBomb()
{
    if (const auto i = nextBomb())
    {
        fallingBombs_.emplace_back(pylonLoads_[*i], *aircraft().structure().pylonPosition(*i), bodyState(aircraft()));
        pylonLoads_[*i] = BombType::empty;
        return true;
    }
    return false;
}

std::optional<BombImpact> FlightWorld::predictBombImpact() const
{
    if (const auto i = nextBomb())
        return AircraftBomb(pylonLoads_[*i], *aircraft().structure().pylonPosition(*i), bodyState(aircraft())).predict(terrain());
    return std::nullopt;
}

void FlightWorld::stepOrdnance()
{
    std::erase_if(fallingBombs_, [&](AircraftBomb& bomb) {
        if (const auto impact = bomb.step(terrain()))
        {
            bombImpact(impact->point, impact->normal, bombPreset(bomb.type()).craterRadius);
            return true;
        }
        return bomb.expired();
    });
}

void FlightWorld::submitOrdnance(RenderQueue& queue) const
{
    if (!hasPylons()) return;
    const auto& structure = aircraft().structure();
    const auto& pose = aircraft().transform();
    const auto translate = [](glm::vec3 point) { return glm::translate(glm::mat4{1}, point); };
    const auto plane = translate(pose.position) * glm::mat4_cast(pose.rotation);
    for (std::size_t i = 0; i < structure.layout().pylons.size(); ++i)
        if (const auto mount = structure.pylonPosition(i))
        {
            queue.push_back({*pylonMesh_, *material_, plane * translate(*mount)});
            if (const auto& mesh = bombMeshes_[static_cast<std::size_t>(pylonLoads_[i])])
                queue.push_back({*mesh, *material_, plane * translate(*mount + bombOffset)});
        }
    constexpr glm::vec3 up{0, 1, 0};
    for (const auto& bomb : fallingBombs_)
    {
        const auto velocity = bomb.velocity();
        const auto direction = glm::length(velocity) > 0.01f ? glm::normalize(velocity) : glm::vec3{0, 0, -1};
        const auto rotation = glm::quatLookAtRH(direction, std::abs(direction.y) > 0.98f ? glm::vec3{1, 0, 0} : up);
        queue.push_back({*bombMeshes_[static_cast<std::size_t>(bomb.type())], *material_,
                         translate(bomb.position()) * glm::mat4_cast(rotation)});
    }
}

void FlightWorld::resetPeerAircraft(std::uint32_t id)
{
    peers_.at(id)->reset();
    peerWeapons(id).reset();
}

AircraftInstance& FlightWorld::spawnAiAircraft()
{
    if (aiAircraft_) return *aiAircraft_;
    auto instance = std::make_unique<AircraftInstance>(entities(), physics(), terrain(), remoteAircraftMaterial());
    const auto player = aircraft_ ? aircraft().transform() : instance->transform();
    auto direction = player.rotation * glm::vec3{0, 0, -1};
    direction.y = 0;
    direction = glm::length(direction) > 0.01f ? glm::normalize(direction) : glm::vec3{0, 0, -1};
    const auto right = glm::cross(direction, glm::vec3{0, 1, 0});
    // Leave enough distance to see the AI above the patrol's highest terrain from the chase camera.
    auto position = player.position + direction * 1800.0f + right * 100.0f;
    autopilot_.emplace(terrain(), position + right * AircraftAutopilot::patrolRadius, player.position.y);
    position.y = autopilot_->cruiseAltitude();
    const auto rotation = glm::quatLookAtRH(direction, glm::vec3{0, 1, 0}) *
                          glm::angleAxis(glm::radians(1.8f), glm::vec3{1, 0, 0});
    instance->state().aim = direction;
    physics().resetBody(instance->entity(), {position, rotation}, direction * AircraftAutopilot::cruiseSpeed, glm::vec3{0});
    auto* aircraft = instance.get();
    addVehicle(std::move(instance));
    aiAircraft_ = aircraft;
    return *aiAircraft_;
}

void FlightWorld::updateControls()
{
    if (aiAircraft_ && !aiAircraft_->destroyed())
        autopilot_->update(aiAircraft_->state(), physics().bodyState(aiAircraft_->entity()), terrain());
}

void FlightWorld::dropCube(const glm::vec3& position, const glm::vec3& forward)
{
    if (cube_ == entt::null) return;
    auto center = position + forward * 155.0f;
    center.y = std::max(center.y, terrain().heightAt(center.x, center.z) + cubeHalfSize + 25.0f);
    const auto direction = glm::normalize(glm::vec3{forward.x, 0, forward.z});
    const auto tilt = glm::angleAxis(0.32f, glm::normalize(glm::vec3{1.0f, 0.0f, -0.6f}));
    physics().resetBody(cube_, {center, tilt}, direction * 2.0f, {0.22f, 0.35f, -0.15f});
}
