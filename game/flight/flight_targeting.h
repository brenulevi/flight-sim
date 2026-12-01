#pragma once

#include <optional>
#include <entt/entity/registry.hpp>
#include <glm/mat4x4.hpp>
#include <glm/vec2.hpp>
#include <glm/vec3.hpp>

class PhysicsWorld;
class Terrain;

struct FlightTargetInfo
{
    entt::entity entity = entt::null;
    glm::vec3 position{0};
    float range = 0;
    float speed = 0;
    float altitudeAgl = 0;
    float closingSpeed = 0; // Positive when the distance between the aircraft is decreasing.
};

class FlightTargeting
{
public:
    static constexpr float maximumRange = 8000.0f;
    // Select within 48 pixels at a 600-pixel viewport height, centered on the aim marker.
    // Clicking the selected aircraft again, or empty space, releases the lock.
    void designate(const entt::registry& entities, entt::entity observer, const glm::vec3& eye,
                   const glm::vec3& aim, const glm::mat4& viewProjection, glm::vec2 viewport, const Terrain& terrain);
    void update(const entt::registry& entities, entt::entity observer, const glm::vec3& eye, const Terrain& terrain);
    std::optional<FlightTargetInfo> info(const entt::registry& entities, entt::entity observer,
                                       const PhysicsWorld& physics, const Terrain& terrain) const;
    entt::entity target() const { return target_; }
    void clear() { target_ = entt::null; }

private:
    entt::entity target_ = entt::null;
};
