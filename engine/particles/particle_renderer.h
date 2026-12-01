#pragma once

#include <vector>
#include <entt/entity/fwd.hpp>
#include <glm/vec2.hpp>
#include <glm/vec4.hpp>
#include "rendering/render_view.h"
#include "rendering/shader.h"
#include "rendering/vertex_buffer.h"
#include "rendering/vertex_array.h"

class ParticleRenderer
{
public:
    ParticleRenderer();
    void draw(const entt::registry& entities, const RenderView& view);

private:
    struct Sprite
    {
        glm::vec4 centerAndRadius, color;
        glm::vec3 shapeSeedAge;
        float depth;
    };
    Shader shader_;
    VertexBuffer buffer_;
    VertexArray array_;
    std::vector<Sprite> sprites_;
    std::vector<Sprite> voxels_;
};
