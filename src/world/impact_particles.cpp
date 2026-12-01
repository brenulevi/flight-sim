#include "impact_particles.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <functional>
#include <numbers>

#include <glm/common.hpp>
#include <glm/geometric.hpp>

#include "physics/physics_world.h"
#include "rendering/vertex_buffer_layout.h"
#include "terrain.h"

namespace
{
    constexpr std::size_t particleCapacity = 512;
    constexpr glm::vec3 up{0, 1, 0};
}

ImpactParticles::ImpactParticles()
    : shader_(Shader::fromFiles(MINE_FLIGHT_SHADER_DIR "/impact_particles.vert",
                                MINE_FLIGHT_SHADER_DIR "/impact_particles.frag")),
      buffer_(nullptr, 0, GL_STREAM_DRAW)
{
    const VertexBufferLayout layout(sizeof(Sprite), {
        {0, 4, GL_FLOAT, GL_FALSE, offsetof(Sprite, centerAndRadius)},
        {1, 4, GL_FLOAT, GL_FALSE, offsetof(Sprite, color)},
        {2, 2, GL_FLOAT, GL_FALSE, offsetof(Sprite, kindAndSeed)},
    });
    array_.addVertexBuffer(buffer_, layout);
    for (const auto& attribute : layout.attributes())
    {
        glVertexAttribDivisor(attribute.location, 1);
    }
    particles_.reserve(particleCapacity);
    sprites_.reserve(particleCapacity);
}

void ImpactParticles::emit(const TerrainImpact& impact)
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
    const auto overflow = particles_.size() + clods + puffs;
    if (overflow > particleCapacity)
    {
        particles_.erase(particles_.begin(), particles_.begin() + (overflow - particleCapacity));
    }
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
        particles_.push_back({position, velocity, color, dust ? sample(0.45f, 1.5f) : sample(0.055f, 0.24f),
                              dust ? -sample(0.0f, 0.32f) : 0.0f,
                              dust ? sample(1.5f, 3.2f) : sample(1.75f, 4.2f), sample(0.0f, 91.0f), dust});
    }
}

void ImpactParticles::step(float seconds, const Terrain& terrain)
{
    for (auto& particle : particles_)
    {
        const float elapsed = std::min(seconds, particle.age + seconds);
        particle.age += seconds;
        if (elapsed <= 0.0f || particle.settled)
        {
            continue;
        }
        if (particle.dust)
        {
            particle.velocity = particle.velocity * std::exp(-1.35f * elapsed) + up * (0.65f * elapsed);
            particle.position += particle.velocity * elapsed;
            continue;
        }

        particle.velocity.y -= 9.81f * elapsed;
        auto next = particle.position + particle.velocity * elapsed;
        float floor = terrain.heightAt(next.x, next.z) + particle.radius;
        if (next.y < floor)
        {
            const float previousFloor = terrain.heightAt(particle.position.x, particle.position.z) + particle.radius;
            if (floor > previousFloor + 0.2f && particle.position.y < floor)
            {
                // The particle hit a column's side. Keep it outside rather than lifting it onto the top.
                next.x = particle.position.x;
                next.z = particle.position.z;
                particle.velocity.x *= -0.29f;
                particle.velocity.z *= -0.29f;
                floor = previousFloor;
            }
            if (next.y < floor)
            {
                next.y = floor;
                particle.velocity.y = std::max(0.0f, -particle.velocity.y * 0.29f);
                particle.velocity.x *= 0.64f;
                particle.velocity.z *= 0.64f;
                particle.settled = glm::dot(particle.velocity, particle.velocity) < 0.65f;
            }
        }
        particle.position = next;
    }
    std::erase_if(particles_, [](const Particle& particle) { return particle.age >= particle.lifetime; });
}

void ImpactParticles::draw(const glm::mat4& viewProjection, const glm::mat4& projection)
{
    sprites_.clear();
    for (const auto& particle : particles_)
    {
        if (particle.age < 0.0f)
        {
            continue;
        }
        const float fraction = particle.age / particle.lifetime;
        const float fade = 1.0f - glm::smoothstep(particle.dust ? 0.12f : 0.70f, 1.0f, fraction);
        const float opacity = particle.dust ? 0.26f * fade * glm::smoothstep(0.0f, 0.16f, particle.age) : fade;
        const float radius = particle.dust ? particle.radius + 2.8f * fraction : particle.radius;
        const float depth = (viewProjection * glm::vec4{particle.position, 1.0f}).w;
        if (depth > 0.0f && opacity > 0.0f)
        {
            sprites_.push_back({{particle.position, radius}, {particle.color, opacity},
                                {particle.dust ? 1.0f : 0.0f, particle.seed}, depth});
        }
    }
    if (sprites_.empty())
    {
        return;
    }
    std::ranges::sort(sprites_, std::greater{}, &Sprite::depth);
    shader_.use();
    shader_.setMat4("viewProjection", viewProjection);
    shader_.setVec3("projectionScale", {projection[0][0], projection[1][1], 0.0f});
    array_.bind();
    buffer_.bind();
    glBufferData(GL_ARRAY_BUFFER, static_cast<GLsizeiptr>(sprites_.size() * sizeof(Sprite)), sprites_.data(), GL_STREAM_DRAW);
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    glDepthMask(GL_FALSE);
    glDrawArraysInstanced(GL_TRIANGLES, 0, 6, static_cast<GLsizei>(sprites_.size()));
    glDepthMask(GL_TRUE);
    glDisable(GL_BLEND);
}
