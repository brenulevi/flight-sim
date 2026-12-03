#include "impact_particles.h"
#include <algorithm>
#include <cmath>
#include <numbers>
#include <glm/common.hpp>
#include <glm/geometric.hpp>
#include "physics/physics_world.h"
#include "terrain/terrain.h"
namespace { constexpr glm::vec3 up{0,1,0}; }

ImpactParticles::ImpactParticles() : system_(std::make_shared<ParticleSystem>(512)) {}

void ImpactParticles::emit(const StaticImpact& impact)
{
    const float strength = glm::smoothstep(5.0f, 55.0f, impact.closingSpeed);
    const auto tangentVelocity = impact.velocity + impact.normal * impact.closingSpeed;
    const auto drift = tangentVelocity * (0.21f / std::max(1.0f, glm::length(tangentVelocity) / 52.0f));
    const auto reference = std::abs(impact.normal.y) > 0.9f ? glm::vec3{1, 0, 0} : up;
    const auto side = glm::normalize(glm::cross(impact.normal, reference));
    const auto across = glm::cross(impact.normal, side);
    auto sample = [this](float low, float high) {
        return std::uniform_real_distribution<float>(low, high)(random_);
    };

    const int clods = static_cast<int>(std::lerp(27.0f, 110.0f, strength));
    const int puffs = static_cast<int>(std::lerp(26.0f, 82.0f, strength));
    std::vector<ParticleSpawn> burst;
    burst.reserve(clods+puffs);
    for (int i = 0; i < clods + puffs; ++i)
    {
        const bool dust = i >= clods;
        const float angle = sample(0.0f, 2.0f * std::numbers::pi_v<float>);
        const auto radial = side * std::cos(angle) + across * std::sin(angle);
        const float spread = std::lerp(0.75f, 1.6f, strength);
        const auto position = impact.point + impact.normal * (dust ? 0.75f : 0.38f) +
                              radial * sample(0.0f, 0.7f);
        const auto velocity = dust
            ? radial * sample(1.5f, 6.5f) * spread + impact.normal * sample(0.8f, 4.0f) + up * 1.2f + drift * 0.85f
            : (radial * sample(1.8f, 11.0f) + impact.normal * sample(3.0f, 14.0f) + up * 1.6f) * spread + drift;
        const auto color = dust
            ? glm::vec3{0.66f, 0.52f, 0.36f} * sample(0.76f, 1.08f)
            : glm::vec3{0.39f, 0.26f, 0.15f} * sample(0.61f, 1.36f);
        ParticleSpawn particle;
        particle.position=position; particle.velocity=velocity;
        particle.color={color,dust ? 0.26f : 1.0f};
        particle.radius=dust ? sample(0.45f,1.5f) : sample(0.055f,0.24f);
        particle.endRadius=particle.radius+(dust ? 2.8f : 0.0f);
        particle.delay=dust ? sample(0.0f,0.32f) : 0;
        particle.lifetime=dust ? sample(1.5f,3.2f) : sample(1.75f,4.2f);
        particle.seed=sample(0.0f,91.0f);
        particle.shape=dust ? ParticleShape::Cloud : ParticleShape::Debris;
        particle.acceleration=dust ? up*0.65f : -up*9.81f;
        particle.drag=dust ? 1.35f : 0;
        particle.fadeIn=dust ? 0.16f : 0;
        particle.fadeOutFraction=dust ? 0.12f : 0.70f;
        particle.collision={ !dust,0.29f,0.64f,std::sqrt(0.65f),0.2f };
        burst.push_back(particle);
    }
    system_->emit(burst);
}

void ImpactParticles::step(float seconds, const Terrain& terrain)
{
    system_->update(seconds,[&terrain](float x,float z){ return terrain.heightAt(x,z); });
}

void ImpactParticles::emitBlast(glm::vec3 point, glm::vec3 normal, float radius)
{
    emit({point, normal, radius * 10.0f, -normal * radius * 10.0f});
    std::uniform_real_distribution<float> unit(0.0f, 1.0f);
    constexpr glm::vec4 gold{1.0f, 0.65f, 0.13f, 0.9f};
    constexpr glm::vec4 orange{0.95f, 0.24f, 0.04f, 0.75f};
    for (int i = 0; i < 40; ++i)
    {
        const float angle = unit(random_) * 2.0f * std::numbers::pi_v<float>;
        const glm::vec3 direction{std::cos(angle), unit(random_) + 0.2f, std::sin(angle)};
        ParticleSpawn puff;
        puff.position = point + normal * 0.3f + direction * (radius * 0.2f * unit(random_));
        puff.velocity = direction * radius * (1.0f + unit(random_) * 2.0f);
        puff.acceleration = up * 1.6f;
        puff.color = glm::mix(gold, orange, unit(random_));
        puff.radius = radius * 0.12f;
        puff.endRadius = radius * 0.48f;
        puff.lifetime = 0.28f + 0.32f * unit(random_);
        puff.drag = 2.0f;
        puff.seed = 80.0f * unit(random_);
        puff.shape = ParticleShape::Cloud;
        system_->emit(puff);
    }
}
