#pragma once

#include <memory>
#include <random>
#include "particles/particle_system.h"

class Terrain;
struct StaticImpact;

// Game preset: decides burst counts, colors, launch velocities, and terrain query.
class ImpactParticles
{
public:
    ImpactParticles();
    void emit(const StaticImpact& impact);
    void emitBlast(glm::vec3 point, glm::vec3 normal, float radius);
    void step(float seconds, const Terrain& terrain);
    std::shared_ptr<ParticleSystem> system() const { return system_; }

private:
    std::shared_ptr<ParticleSystem> system_;
    std::mt19937 random_{42617};
};
