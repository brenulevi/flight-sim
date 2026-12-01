#include "application.h"

#include <algorithm>
#include <optional>

#include "sandbox_scene.h"
#include "world/world_scene.h"

Application::Application()
{
    window_ = std::make_unique<Window>(800, 600, "MineFlight");
    renderer_ = std::make_unique<Renderer>();
}

void Application::run(bool showSandbox)
{
    std::optional<SandboxScene> sandbox;
    std::optional<WorldScene> world;
    if (showSandbox)
    {
        sandbox.emplace();
    }
    else
    {
        world.emplace();
        window_->setCursorCaptured(true);
    }

    const double startTime = glfwGetTime();
    double previousTime = startTime;
    double nextTitleUpdate = startTime;
    while (!window_->shouldClose())
    {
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
        if (world)
        {
            const auto& input = window_->input();
            if (input.key(GLFW_KEY_ESCAPE).pressed)
            {
                window_->setCursorCaptured(false);
            }
            else if (input.mouseButton(GLFW_MOUSE_BUTTON_LEFT).pressed)
            {
                window_->setCursorCaptured(true);
            }
            const auto [inputWidth, inputHeight] = window_->contentSize();
            world->update(input, deltaSeconds, window_->cursorCaptured(), inputWidth, inputHeight);
            world->submit(*renderer_, width, height);
            if (now >= nextTitleUpdate)
            {
                window_->setTitle(world->status().c_str());
                nextTitleUpdate = now + 0.15;
            }
        }
        else
        {
            sandbox->submit(*renderer_, width, height, static_cast<float>(now - startTime));
        }
        window_->swapBuffers();
        window_->pollEvents();
    }
}
