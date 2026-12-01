#pragma once

#include <glm/vec3.hpp>

class AircraftInstance;
class PhysicsWorld;
class Terrain;
class TerrainCollision;
class TerrainStreamer;
class ImpactParticles;

class AircraftCrashSystem
{
public:
    static constexpr float craterInterval = 0.12f;
    AircraftCrashSystem(AircraftInstance& aircraft, PhysicsWorld& physics, Terrain& terrain,
                        TerrainCollision& collision, TerrainStreamer& chunks, ImpactParticles& particles);
    // Once per frame, after physics: turns the strongest crushing contact into a crater and dust.
    void update(float seconds);
    const glm::vec3& point() const { return point_; }

private:
    AircraftInstance& aircraft_;
    PhysicsWorld& physics_;
    Terrain& terrain_;
    TerrainCollision& collision_;
    TerrainStreamer& chunks_;
    ImpactParticles& particles_;
    glm::vec3 point_{0};
    float cooldown_ = 0;
};
