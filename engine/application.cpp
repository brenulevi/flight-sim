#include "application.h"

#include <algorithm>
#include <stdexcept>

#include "frame_trace.h"
#include "platform/window.h"
#include "rendering/renderer.h"
#include "scene/scene.h"
#include "scene/scene_manager.h"

Application::Application(const ApplicationConfig& config) : title_(config.title)
{
    window_ = std::make_unique<Window>(config.width, config.height, config.title.c_str());
    renderer_ = std::make_unique<Renderer>();
    scenes_ = std::make_unique<SceneManager>();
}

Application::~Application() = default;

SceneManager& Application::scenes() { return *scenes_; }

void Application::run()
{
    // Also release the active scene when an update, render, or transition throws.
    struct SceneScope
    {
        SceneManager& scenes;
        ~SceneScope() { scenes.clear(); }
    } scope{*scenes_};
    scenes_->applyPendingChange();
    if (!scenes_->active()) throw std::logic_error("Application requires an initial scene request");
    window_->setCursorCaptured(scenes_->active()->capturesCursor());

    FrameTrace trace;
    const double startTime = glfwGetTime();
    double sceneStartTime = startTime;
    double previousTime = startTime;
    double nextTitleUpdate = startTime;
    while (!window_->shouldClose())
    {
        if (scenes_->applyPendingChange())
        {
            window_->setCursorCaptured(scenes_->active()->capturesCursor());
            previousTime = sceneStartTime = nextTitleUpdate = glfwGetTime();
        }
        auto& scene = *scenes_->active();
        const auto [width, height] = window_->framebufferSize();
        if (width <= 0 || height <= 0)
        {
            window_->waitEvents();
            previousTime = glfwGetTime();
            continue;
        }

        const double now = glfwGetTime();
        const float deltaSeconds = static_cast<float>(std::min(now - previousTime, 0.1));
        previousTime = now;
        const auto& input = window_->input();
        const bool capturesCursor = scene.capturesCursor();
        if (capturesCursor)
        {
            if (input.key(GLFW_KEY_ESCAPE).pressed)
            {
                window_->setCursorCaptured(false);
            }
            else if (input.mouseButton(GLFW_MOUSE_BUTTON_LEFT).pressed)
            {
                window_->setCursorCaptured(true);
            }
        }
        const auto [inputWidth, inputHeight] = window_->contentSize();
        trace.begin(width, height);
        {
            FrameTrace::Scope timing(FrameTrace::Update);
            scene.update({input, deltaSeconds, static_cast<float>(now - sceneStartTime),
                          window_->cursorCaptured(), inputWidth, inputHeight, *scenes_});
            if (scene.capturesCursor() != capturesCursor)
                window_->setCursorCaptured(!capturesCursor);
        }
        {
            FrameTrace::Scope timing(FrameTrace::Render);
            FrameTrace::gpuMark(FrameTrace::RenderStart);
            renderer_->renderScene(scene, width, height);
            FrameTrace::gpuMark(FrameTrace::RenderEnd);
        }
        if (now >= nextTitleUpdate)
        {
            const auto title = scene.status();
            window_->setTitle(title.empty() ? title_.c_str() : title.c_str());
            nextTitleUpdate = now + 0.15;
        }
        {
            FrameTrace::Scope timing(FrameTrace::Swap);
            window_->swapBuffers();
        }
        {
            FrameTrace::Scope timing(FrameTrace::Events);
            window_->pollEvents();
        }
        trace.end();
    }
}
