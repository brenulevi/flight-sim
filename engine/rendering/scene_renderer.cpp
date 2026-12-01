#include "renderer.h"

#include <glad/gl.h>

#include "frame_trace.h"
#include "render_system.h"
#include "scene/scene.h"
#include "ui/ui_renderer.h"

namespace
{
    void restoreWorldState()
    {
        glEnable(GL_DEPTH_TEST);
        glDepthMask(GL_TRUE);
        glDisable(GL_BLEND);
    }
}

void Renderer::renderScene(Scene& scene, int width, int height)
{
    if (width <= 0 || height <= 0) return;
    const auto& camera = scene.camera();
    const RenderView view{width, height, camera.projection(static_cast<float>(width) / height),
                          camera.view(), camera.position()};
    sceneQueue_.clear();
    // Queue references must not outlive a scene, including when a pass throws.
    struct FrameScope
    {
        RenderQueue& queue;
        ~FrameScope() { queue.clear(); restoreWorldState(); }
    } scope{sceneQueue_};
    collectRenderItems(scene.registry(), sceneQueue_);
    for (const auto& source : scene.renderSources()) source(sceneQueue_);
    renderScene(sceneQueue_, collectSceneLighting(scene.registry()), scene.environment(), view);
    {
        FrameTrace::Scope timing(FrameTrace::ParticleSubmission);
        FrameTrace::gpuMark(FrameTrace::ParticlesStart);
        renderParticles(scene.registry(),view);
        FrameTrace::gpuMark(FrameTrace::ParticlesEnd);
    }
    for (const auto& pass : scene.effectPasses())
    {
        restoreWorldState();
        glDepthMask(GL_FALSE);
        glEnable(GL_BLEND);
        glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
        pass(view);
    }
    if (!scene.uiLayers().empty())
    {
        if (!ui_) ui_ = std::make_unique<UiRenderer>();
        for (const auto& layer : scene.uiLayers())
        {
            ui_->canvas().clear({width,height});
            layer(ui_->canvas(),view);
            ui_->draw(ui_->canvas());
        }
    }
    for (const auto& pass : scene.overlayPasses())
    {
        restoreWorldState();
        glDisable(GL_DEPTH_TEST);
        glDepthMask(GL_FALSE);
        glEnable(GL_BLEND);
        glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
        pass(view);
    }
}
