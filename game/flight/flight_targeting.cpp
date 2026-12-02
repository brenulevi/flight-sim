#include "flight_targeting.h"

#include "vehicles/vehicle_instance.h"

#include <algorithm>
#include <cmath>
#include <limits>

#include "flight_model.h"
#include "terrain/terrain.h"

namespace
{
    bool liveAircraft(const entt::registry& entities, entt::entity entity)
    {
        if (!entities.valid(entity) || !entities.all_of<Aircraft, Transform>(entity)) return false;
        const auto& aircraft = entities.get<Aircraft>(entity);
        return !aircraft.crashed && !aircraft.obliterated;
    }

    bool lineOfSight(const glm::vec3& eye, const glm::vec3& position, const Terrain& terrain)
    {
        const auto delta = position - eye;
        const float range = glm::length(delta);
        if (range < 0.01f) return true;
        const auto direction = delta / range;
        for (float distance = 0; distance < range; distance += Terrain::cellSize)
            if (terrain.solidAt(eye + direction * distance)) return false;
        return !terrain.solidAt(position);
    }
}

void FlightTargeting::designate(const entt::registry& entities, entt::entity observer, const glm::vec3& eye,
                                const glm::vec3& aim, const glm::mat4& viewProjection, glm::vec2 viewport,
                                const Terrain& terrain)
{
    if (viewport.x <= 0 || viewport.y <= 0 || !liveAircraft(entities, observer)) { clear(); return; }
    const auto cursor = viewProjection * glm::vec4{aim, 0};
    if (cursor.w <= 0.001f || std::abs(cursor.x) > cursor.w || std::abs(cursor.y) > cursor.w) { clear(); return; }
    const glm::vec2 cursorNdc = glm::vec2{cursor} / cursor.w;
    const auto& origin = entities.get<Transform>(observer).position;
    entt::entity best = entt::null;
    float bestDistance = std::pow(48.0f * viewport.y / 600.0f, 2);
    float bestRange = std::numeric_limits<float>::max();
    const auto aircraft = entities.view<const Aircraft, const Transform>();
    for (const auto entity : aircraft)
    {
        if (entity == observer || !liveAircraft(entities, entity)) continue;
        const auto& position = aircraft.get<const Transform>(entity).position;
        const float range = glm::distance(position, origin);
        if (range > maximumRange) continue;
        const auto clip = viewProjection * glm::vec4{position, 1};
        if (clip.w <= 0.001f || std::abs(clip.x) > clip.w || std::abs(clip.y) > clip.w || std::abs(clip.z) > clip.w) continue;
        const auto offset = (glm::vec2{clip} / clip.w - cursorNdc) * viewport * 0.5f;
        const float distance = glm::dot(offset, offset);
        if (distance > bestDistance || (distance == bestDistance && range >= bestRange)) continue;
        if (!lineOfSight(eye, position, terrain)) continue;
        best = entity;
        bestDistance = distance;
        bestRange = range;
    }
    target_ = best == target_ ? entt::null : best;
}

void FlightTargeting::update(const entt::registry& entities, entt::entity observer, const glm::vec3& eye,
                             const Terrain& terrain)
{
    if (target_ == entt::null) return;
    if (target_ == observer || !liveAircraft(entities, observer) || !liveAircraft(entities, target_)) { clear(); return; }
    const auto& position = entities.get<Transform>(target_).position;
    if (glm::distance(entities.get<Transform>(observer).position, position) > maximumRange || !lineOfSight(eye, position, terrain)) clear();
}

std::optional<FlightTargetInfo> FlightTargeting::info(const entt::registry& entities, entt::entity observer,
                                                    const PhysicsWorld& physics, const Terrain& terrain) const
{
    if (!liveAircraft(entities, observer) || !liveAircraft(entities, target_)) return std::nullopt;
    const auto readBody = [&](entt::entity entity) {
        if (const auto* replica = entities.try_get<ReplicatedVehiclePose>(entity)) return replica->body;
        return physics.bodyState(entity);
    };
    const auto body = readBody(target_);
    const auto ownBody = readBody(observer);
    const auto delta = body.transform.position - ownBody.transform.position;
    const float range = glm::length(delta);
    return FlightTargetInfo{target_, body.transform.position, range, glm::length(body.linearVelocity),
        body.transform.position.y - terrain.heightAt(body.transform.position.x, body.transform.position.z),
        range > 0.01f ? glm::dot(ownBody.linearVelocity - body.linearVelocity, delta / range) : 0.0f};
}
