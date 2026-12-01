#pragma once

#include <functional>
#include <span>
#include <vector>
#include <glm/vec3.hpp>
#include <glm/vec4.hpp>

enum class ParticleShape { Debris, Cloud, Disc, Voxel };

struct ParticleCollision
{
    bool enabled = false;
    float restitution = 0.3f;
    float friction = 0.6f;
    float settleSpeed = 0.8f;
    float stepThreshold = 0.2f;
};

struct ParticleSpawn
{
    glm::vec3 position{0}, velocity{0}, acceleration{0,-9.81f,0};
    glm::vec4 color{1};
    float radius = 0.1f, endRadius = 0.1f;
    float lifetime = 1, delay = 0;
    float drag = 0, fadeIn = 0, fadeOutFraction = 0.7f;
    float seed = 0;
    ParticleShape shape = ParticleShape::Disc;
    ParticleCollision collision;
};

struct Particle : ParticleSpawn
{
    float age = 0;
    bool settled = false;
};

// World-space CPU simulation. A game may provide a heightfield without engine
// dependencies on its terrain or collision representation.
class ParticleSystem
{
public:
    using HeightSampler = std::function<float(float,float)>;
    explicit ParticleSystem(std::size_t capacity = 1024);
    void emit(const ParticleSpawn& particle);
    void emit(std::span<const ParticleSpawn> particles);
    void update(float seconds, const HeightSampler& heightAt = {});
    void clear() { particles_.clear(); }
    std::span<const Particle> particles() const { return particles_; }
    std::size_t capacity() const { return capacity_; }

private:
    std::size_t capacity_;
    std::vector<Particle> particles_;
};
