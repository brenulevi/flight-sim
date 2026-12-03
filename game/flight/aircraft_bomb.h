#pragma once

#include "aircraft_layout.h"
#include "weapons/ballistics.h"

class Terrain;

struct BombPreset
{
    std::string_view name;
    float craterRadius;
    float modelScale;
    glm::vec3 color;
};

inline constexpr std::array<BombPreset, static_cast<std::size_t>(BombType::count)> bombPresets{{
    {"EMPTY", 0.0f, 0.0f, {0, 0, 0}},
    {"LIGHT", 2.0f, 0.8f, {0.33f, 0.53f, 0.37f}},
    {"MEDIUM", 3.5f, 1.0f, {0.40f, 0.40f, 0.54f}},
    {"HEAVY", 5.5f, 1.2f, {0.48f, 0.31f, 0.22f}},
}};

constexpr const BombPreset& bombPreset(BombType type) { return bombPresets.at(static_cast<std::size_t>(type)); }
inline constexpr glm::vec3 bombOffset{0, -0.34f, 0};

struct BombImpact
{
    glm::vec3 point;
    glm::vec3 normal;
    float seconds;
};

class AircraftBomb
{
public:
    AircraftBomb(BombType type, glm::vec3 mount, const BodyState& body);
    std::optional<BombImpact> step(const Terrain& terrain);
    std::optional<BombImpact> predict(const Terrain& terrain) const;
    bool expired() const { return tick_ >= maxTicks; }
    BombType type() const { return type_; }
    glm::vec3 position() const { return position_; }
    glm::vec3 velocity() const;

private:
    static constexpr int maxTicks = static_cast<int>(24.0f / PhysicsWorld::fixedStep + 0.5f);
    BombType type_;
    glm::vec3 origin_, initialVelocity_, position_;
    int tick_ = 0;
};
