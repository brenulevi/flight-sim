#include <algorithm>
#include <cstdlib>
#include <memory>
#include <stdexcept>

#include <GLFW/glfw3.h>

#include "game.h"
#include "platform/window.h"
#include "scene/scene.h"
#include "scene/scene_manager.h"

namespace
{
    struct State
    {
        int firstRenders = 0;
        int secondRenders = 0;
        bool firstDestroyed = false;
    };

    class BootstrapScene final : public Scene
    {
    public:
        BootstrapScene(std::shared_ptr<State> state, bool first) : state_(std::move(state)), first_(first)
        {
            if (!glfwGetCurrentContext()) throw std::runtime_error("Factory ran before context creation");
            addOverlayPass([this](const RenderView&) {
                if (first_) ++state_->firstRenders;
                else ++state_->secondRenders;
            });
        }
        ~BootstrapScene() override
        {
            if (!glfwGetCurrentContext()) std::abort();
            if (first_) state_->firstDestroyed = true;
        }
        void onEnter() override
        {
            if (!first_ && (!state_->firstDestroyed || state_->firstRenders != 1))
                throw std::runtime_error("Scene transition skipped the previous frame or its cleanup");
        }
        void update(const SceneUpdate& frame) override
        {
            if (first_) frame.scenes.requestScene("second");
            else glfwSetWindowShouldClose(glfwGetCurrentContext(), GLFW_TRUE);
        }
        void onExit() noexcept override
        {
            if ((first_ ? state_->firstRenders : state_->secondRenders) != 1) std::abort();
        }

    private:
        std::shared_ptr<State> state_;
        bool first_;
    };
}

GameConfig configureGame(std::span<const std::string_view> arguments)
{
    // Configure a hidden test window before the engine creates its context.
    if (!Window::initializePlatform()) throw std::runtime_error("Entry-point tests require a display");
    glfwWindowHint(GLFW_VISIBLE, GLFW_FALSE);
    const auto state = std::make_shared<State>();
    return {
        .application = {64, 64, "Engine entry-point tests"},
        .initialScene = std::ranges::find(arguments, "--missing-scene") != arguments.end() ? "missing" : "first",
        .registerScenes = [state](SceneManager& scenes) {
            scenes.registerScene("first", [state] { return std::make_unique<BootstrapScene>(state, true); });
            scenes.registerScene("second", [state] { return std::make_unique<BootstrapScene>(state, false); });
        },
    };
}
