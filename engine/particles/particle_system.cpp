#include "particle_system.h"
#include "frame_trace.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <glm/geometric.hpp>

namespace
{
    bool finite(const glm::vec3& value)
    { return std::isfinite(value.x) && std::isfinite(value.y) && std::isfinite(value.z); }

    void validate(const ParticleSpawn& p)
    {
        if (!finite(p.position) || !finite(p.velocity) || !finite(p.acceleration) ||
            !finite(glm::vec3(p.color)) || !std::isfinite(p.color.a) || p.color.a < 0 ||
            !std::isfinite(p.radius) || p.radius < 0 || !std::isfinite(p.endRadius) || p.endRadius < 0 ||
            !std::isfinite(p.lifetime) || p.lifetime <= 0 || !std::isfinite(p.delay) || p.delay < 0 ||
            !std::isfinite(p.drag) || p.drag < 0 || !std::isfinite(p.fadeIn) || p.fadeIn < 0 ||
            !std::isfinite(p.fadeOutFraction) || p.fadeOutFraction < 0 || p.fadeOutFraction >= 1 || !std::isfinite(p.seed))
            throw std::invalid_argument("Invalid particle spawn parameters");
        const auto& c = p.collision;
        if (!std::isfinite(c.restitution) || c.restitution < 0 || c.restitution > 1 ||
            !std::isfinite(c.friction) || c.friction < 0 || c.friction > 1 ||
            !std::isfinite(c.settleSpeed) || c.settleSpeed < 0 || !std::isfinite(c.stepThreshold) || c.stepThreshold < 0)
            throw std::invalid_argument("Invalid particle collision parameters");
    }
}

ParticleSystem::ParticleSystem(std::size_t capacity) : capacity_(capacity)
{
    if (!capacity) throw std::invalid_argument("Particle capacity must be positive");
    particles_.reserve(capacity);
}
void ParticleSystem::emit(const ParticleSpawn& particle) { emit(std::span(&particle,1)); }
void ParticleSystem::emit(std::span<const ParticleSpawn> particles)
{
    for (const auto& particle : particles) validate(particle);
    if (particles.size() >= capacity_) { particles_.clear(); particles=particles.last(capacity_); }
    const auto overflow = particles_.size()+particles.size();
    if (overflow > capacity_) particles_.erase(particles_.begin(),particles_.begin()+(overflow-capacity_));
    for (const auto& particle : particles) particles_.push_back(Particle{particle,-particle.delay,false});
}

void ParticleSystem::update(float seconds, const HeightSampler& heightAt)
{
    FrameTrace::Scope timing(FrameTrace::ParticleSimulation);
    if (!std::isfinite(seconds) || seconds < 0) throw std::invalid_argument("Particle timestep must be nonnegative");
    for (auto& p : particles_)
    {
        const float elapsed = std::min(seconds,p.age+seconds);
        p.age += seconds;
        if (elapsed <= 0 || p.settled) continue;
        p.velocity = p.velocity*std::exp(-p.drag*elapsed)+p.acceleration*elapsed;
        auto next = p.position+p.velocity*elapsed;
        if (p.collision.enabled && heightAt)
        {
            const float radius=std::lerp(p.radius,p.endRadius,std::clamp(p.age/p.lifetime,0.0f,1.0f));
            float floor = heightAt(next.x,next.z)+radius;
            if (!std::isfinite(floor)) throw std::runtime_error("Particle surface sampler returned an invalid height");
            if (next.y < floor)
            {
                const float previous = heightAt(p.position.x,p.position.z)+radius;
                if (!std::isfinite(previous)) throw std::runtime_error("Particle surface sampler returned an invalid height");
                if (floor > previous+p.collision.stepThreshold && p.position.y < floor)
                {
                    next.x=p.position.x; next.z=p.position.z;
                    p.velocity.x *= -p.collision.restitution;
                    p.velocity.z *= -p.collision.restitution;
                    floor=previous;
                }
                if (next.y < floor)
                {
                    next.y=floor;
                    p.velocity.y=std::max(0.0f,-p.velocity.y*p.collision.restitution);
                    p.velocity.x *= p.collision.friction;
                    p.velocity.z *= p.collision.friction;
                    p.settled=glm::dot(p.velocity,p.velocity)<p.collision.settleSpeed*p.collision.settleSpeed;
                }
            }
        }
        p.position=next;
    }
    std::erase_if(particles_,[](const Particle& p){ return p.age >= p.lifetime; });
}
