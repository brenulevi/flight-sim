#pragma once

#include <random>
#include <vector>

#include <glm/mat4x4.hpp>
#include <glm/vec2.hpp>
#include <glm/vec4.hpp>

#include "rendering/shader.h"
#include "rendering/vertex_array.h"
#include "rendering/vertex_buffer.h"

class Terrain;
struct TerrainImpact;

class ImpactParticles
{
public:
    ImpactParticles();
    void emit(const TerrainImpact& impact);
    void step(float seconds, const Terrain& terrain);
    void draw(const glm::mat4& viewProjection, const glm::mat4& projection);

private:
    struct Particle
    {
        glm::vec3 position;
        glm::vec3 velocity;
        glm::vec3 color;
        float radius;
        float age;
        float lifetime;
        float seed;
        bool dust;
        bool settled = false;
    };

    struct Sprite
    {
        glm::vec4 centerAndRadius;
        glm::vec4 color;
        glm::vec2 kindAndSeed;
        float depth;
    };

    Shader shader_;
    VertexBuffer buffer_;
    VertexArray array_;
    std::mt19937 random_{42617};
    std::vector<Particle> particles_;
    std::vector<Sprite> sprites_;
};
