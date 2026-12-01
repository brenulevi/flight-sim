#pragma once

#include "physics/physics_world.h"

class AircraftInstance;
class Terrain;
class TerrainCollision;
class TerrainStreamer;
class ImpactParticles;

class AircraftCrashSystem
{
public:
    static constexpr float craterInterval = 0.12f;
    AircraftCrashSystem(AircraftInstance& aircraft, Terrain& terrain,
                        TerrainCollision& collision, TerrainStreamer* chunks, ImpactParticles& particles);
    // Once per frame, after physics: turns the strongest crushing contact into a crater and dust.
    std::optional<StaticImpact> update(float seconds);
    const glm::vec3& point() const { return point_; }

private:
    AircraftInstance& aircraft_;
    Terrain& terrain_;
    TerrainCollision& collision_;
    TerrainStreamer* chunks_;
    ImpactParticles& particles_;
    glm::vec3 point_{0};
    float cooldown_ = 0;
};
