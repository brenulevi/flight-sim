#include "flight_world.h"

#include <algorithm>
#include <glm/geometric.hpp>
#include "flight_assets.h"
#include "rendering/material.h"

namespace { constexpr float cubeHalfSize = 4.0f; }

FlightWorld::FlightWorld(entt::registry& entities)
    : entities_(entities), material_(createFlightMaterial()), terrain_(42617u), chunks_(terrain_),
      physics_(entities_), collision_(entities_, physics_, terrain_), aircraft_(entities_, physics_, terrain_, material_),
      crashes_(aircraft_, physics_, terrain_, collision_, chunks_, particles_)
{
    cube_ = entities_.create();
    entities_.emplace<Transform>(cube_);
    entities_.emplace<MeshRenderer>(cube_, createPhysicsCube(cubeHalfSize), material_);
    physics_.attachBox(cube_, glm::vec3{cubeHalfSize}, 12.0f);
    entities_.emplace<ParticleEmitter>(entities_.create(),particles_.system());
}

AircraftInstance& FlightWorld::spawnAiAircraft()
{
    if (aiAircraft_) return *aiAircraft_;
    auto material = std::make_shared<Material>(*material_);
    material->tint = {0.60f, 0.85f, 1.0f};
    aiAircraft_ = std::make_unique<AircraftInstance>(entities_, physics_, terrain_, std::move(material));
    const auto& player = aircraft_.transform();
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
    aiCrashes_ = std::make_unique<AircraftCrashSystem>(*aiAircraft_, physics_, terrain_, collision_, chunks_, particles_);
    return *aiAircraft_;
}

void FlightWorld::update(float deltaSeconds)
{
    collision_.update();
    physics_.update(deltaSeconds, [this](float seconds) {
        aircraft_.updateDebris(seconds);
        if (aiAircraft_)
        {
            aiAircraft_->updateDebris(seconds);
            if (!aiAircraft_->state().obliterated)
                autopilot_->update(aiAircraft_->state(), physics_.bodyState(aiAircraft_->entity()), terrain_);
        }
        particles_.step(seconds, terrain_);
        const auto view = entities_.view<Aircraft>();
        for (const auto entity : view) stepAircraft(physics_, entity, view.get<Aircraft>(entity), seconds);
        aircraft_.beforeStep(seconds, &collision_);
        if (aiAircraft_) aiAircraft_->beforeStep(seconds, &collision_);
    }, [this] {
        aircraft_.afterStep();
        if (aiAircraft_) aiAircraft_->afterStep();
    });
    aircraft_.commitDamage();
    crashes_.update(deltaSeconds);
    aircraft_.updateVoxelDebris(deltaSeconds);
    aircraft_.animate();
    if (aiAircraft_)
    {
        aiAircraft_->commitDamage();
        aiCrashes_->update(deltaSeconds);
        aiAircraft_->updateVoxelDebris(deltaSeconds);
        aiAircraft_->animate();
    }
}

void FlightWorld::streamTerrain(const glm::vec3& eye) { chunks_.update(Terrain::chunkAt(eye.x, eye.z)); }

void FlightWorld::dropCube(const glm::vec3& position, const glm::vec3& forward)
{
    auto center = position + forward * 155.0f;
    center.y = std::max(center.y, terrain_.heightAt(center.x, center.z) + cubeHalfSize + 25.0f);
    const auto direction = glm::normalize(glm::vec3{forward.x, 0, forward.z});
    const auto tilt = glm::angleAxis(0.32f, glm::normalize(glm::vec3{1.0f, 0.0f, -0.6f}));
    physics_.resetBody(cube_, {center, tilt}, direction * 2.0f, {0.22f, 0.35f, -0.15f});
}

void FlightWorld::submitTerrain(RenderQueue& queue, bool wireframe) const
{
    chunks_.submit(queue, *material_, wireframe);
}
