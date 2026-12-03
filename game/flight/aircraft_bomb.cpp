#include "aircraft_bomb.h"

#include <glm/common.hpp>
#include <glm/geometric.hpp>
#include "terrain/terrain.h"

AircraftBomb::AircraftBomb(BombType type, glm::vec3 mount, const BodyState& body)
    : type_(type)
{
    const auto offset = mount + bombOffset;
    origin_ = position_ = body.transform.position + body.transform.rotation * offset;
    const auto arm = body.transform.rotation * (offset - body.centerOfMass);
    initialVelocity_ = body.linearVelocity + glm::cross(body.angularVelocity, arm);
}

glm::vec3 AircraftBomb::velocity() const
{
    return initialVelocity_ + Ballistics::gravity * (tick_ * PhysicsWorld::fixedStep);
}

std::optional<BombImpact> AircraftBomb::step(const Terrain& terrain)
{
    if (expired()) return std::nullopt;
    const auto start = position_;
    position_ = Ballistics::position(origin_, initialVelocity_, ++tick_ * PhysicsWorld::fixedStep);
    if (const auto hit = terrain.trace(start, position_))
        return BombImpact{glm::mix(start, position_, hit->fraction), hit->normal,
                          (tick_ - 1 + hit->fraction) * PhysicsWorld::fixedStep};
    return std::nullopt;
}

std::optional<BombImpact> AircraftBomb::predict(const Terrain& terrain) const
{
    auto trajectory = *this;
    while (!trajectory.expired())
        if (auto impact = trajectory.step(terrain)) return impact;
    return std::nullopt;
}
