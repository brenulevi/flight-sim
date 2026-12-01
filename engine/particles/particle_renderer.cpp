#include "particle_renderer.h"

#include <algorithm>
#include <cstddef>
#include <functional>
#include <cmath>
#include <stdexcept>
#include <glm/common.hpp>
#include <glm/geometric.hpp>
#include <entt/entity/registry.hpp>
#include "frame_trace.h"
#include "particle_system.h"
#include "ecs/components.h"
#include "rendering/vertex_buffer_layout.h"
#include "rendering/transparent_pass.h"

ParticleRenderer::ParticleRenderer()
    : shader_(Shader::fromFiles(ENGINE_SHADER_DIR "/particles.vert",ENGINE_SHADER_DIR "/particles.frag")),
      buffer_(nullptr,0,GL_STREAM_DRAW)
{
    const VertexBufferLayout layout(sizeof(Sprite),{
        {0,4,GL_FLOAT,GL_FALSE,offsetof(Sprite,centerAndRadius)},
        {1,4,GL_FLOAT,GL_FALSE,offsetof(Sprite,color)},
        {2,3,GL_FLOAT,GL_FALSE,offsetof(Sprite,shapeSeedAge)},
    });
    array_.addVertexBuffer(buffer_,layout);
    for (const auto& attribute : layout.attributes()) glVertexAttribDivisor(attribute.location,1);
}

void ParticleRenderer::draw(const entt::registry& entities, const RenderView& view)
{
    sprites_.clear();
    voxels_.clear();
    const auto viewProjection = view.viewProjection();
    const glm::vec4 clipWRow{viewProjection[0].w,viewProjection[1].w,viewProjection[2].w,viewProjection[3].w};
    const glm::vec4 depthRow{-view.view[0].z,-view.view[1].z,-view.view[2].z,-view.view[3].z};
    for (const auto entity : entities.view<const ParticleEmitter>())
    {
        const auto& emitter = entities.get<ParticleEmitter>(entity);
        if (!emitter.visible) continue;
        if (!emitter.system) throw std::runtime_error("Visible particle emitter requires a system");
        for (const auto& p : emitter.system->particles())
        {
            if (p.age < 0) continue;
            const glm::vec4 center{p.position,1};
            if (!(glm::dot(clipWRow,center) > 0)) continue;
            const float fraction=p.age/p.lifetime;
            const float fade=1-glm::smoothstep(p.fadeOutFraction,1.0f,fraction);
            const float fadeIn=p.fadeIn > 0 ? glm::smoothstep(0.0f,p.fadeIn,p.age) : 1.0f;
            const float opacity=p.color.a*fade*fadeIn;
            if (!(opacity > 0)) continue;
            const bool voxel=p.shape==ParticleShape::Voxel;
            const float radius=std::lerp(p.radius,p.endRadius,fraction)*(voxel ? fade : 1.0f);
            const float depth=voxel ? 0.0f : glm::dot(depthRow,center);
            (voxel ? voxels_ : sprites_).push_back({{p.position,radius},{glm::vec3(p.color),voxel ? 1.0f : opacity},
                {static_cast<float>(p.shape),p.seed,p.settled ? 0.0f : p.age},depth});
        }
    }
    if (sprites_.empty() && voxels_.empty()) return;
    FrameTrace::particles(sprites_.size(), voxels_.size());
    std::ranges::sort(sprites_,std::greater{},&Sprite::depth);
    TransparentPass state(true);
    shader_.use();
    shader_.setMat4("viewProjection",viewProjection);
    shader_.setVec3("projectionScale",{view.projection[0][0],view.projection[1][1],0});
    array_.bind(); buffer_.bind();
    if (!voxels_.empty())
    {
        // Opaque cube instances write depth and need no per-voxel sorting or draw calls.
        // Expiring cubes shrink rather than introducing a large transparent pass.
        glDepthMask(GL_TRUE);
        glEnable(GL_CULL_FACE);
        glDisable(GL_BLEND);
        shader_.setInt("voxelPass",1);
        glBufferData(GL_ARRAY_BUFFER,static_cast<GLsizeiptr>(voxels_.size()*sizeof(Sprite)),voxels_.data(),GL_STREAM_DRAW);
        glDrawArraysInstanced(GL_TRIANGLES,0,36,static_cast<GLsizei>(voxels_.size()));
    }
    if (!sprites_.empty())
    {
        glDepthMask(GL_FALSE);
        glDisable(GL_CULL_FACE);
        glEnable(GL_BLEND);
        shader_.setInt("voxelPass",0);
        glBufferData(GL_ARRAY_BUFFER,static_cast<GLsizeiptr>(sprites_.size()*sizeof(Sprite)),sprites_.data(),GL_STREAM_DRAW);
        glDrawArraysInstanced(GL_TRIANGLES,0,6,static_cast<GLsizei>(sprites_.size()));
    }
}
