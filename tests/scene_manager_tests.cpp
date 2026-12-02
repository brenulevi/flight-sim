#include <cstdlib>
#include <exception>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "scene/scene.h"
#include "scene/scene_manager.h"

namespace
{
    void require(bool value, const char* message)
    {
        if (!value) throw std::runtime_error(message);
    }

    template<typename Function>
    void requireFailure(Function&& function, const char* message)
    {
        try { function(); }
        catch (const std::exception&) { return; }
        throw std::runtime_error(message);
    }

    class TracedScene final : public Scene
    {
    public:
        TracedScene(std::string name, std::vector<std::string>& events) : name_(std::move(name)), events_(events)
        {
            events_.push_back(name_ + ":construct");
        }
        ~TracedScene() override { events_.push_back(name_ + ":destroy"); }
        void onEnter() override { events_.push_back(name_ + ":enter"); }
        void onExit() noexcept override { events_.push_back(name_ + ":exit"); }
        void update(const SceneUpdate&) override {}

    private:
        std::string name_;
        std::vector<std::string>& events_;
    };

    void transitions()
    {
        std::vector<std::string> events;
        {
            SceneManager scenes;
            require(!scenes.active() && !scenes.applyPendingChange(), "Manager starts with an active scene");
            for (const std::string name : {"first", "second", "third"})
            {
                scenes.registerScene(name, [&, name] { return std::make_unique<TracedScene>(name, events); });
            }
            requireFailure([&] { scenes.registerScene("first", [] { return std::unique_ptr<Scene>{}; }); },
                           "Duplicate scene registration was accepted");
            requireFailure([&] { scenes.registerScene("", [] { return std::unique_ptr<Scene>{}; }); },
                           "Empty scene name was accepted");
            requireFailure([&] { scenes.registerScene("empty", {}); }, "Missing scene factory was accepted");
            requireFailure([&] { scenes.requestScene("unknown"); }, "Unknown scene request was accepted");

            scenes.requestScene("first");
            require(events.empty() && !scenes.active(), "Request eagerly constructed or activated its scene");
            require(scenes.applyPendingChange(), "Initial scene was not activated");
            const auto* first = scenes.active();
            require(scenes.activeName() == "first", "Initial scene name was lost");
            require(events == std::vector<std::string>{"first:construct", "first:enter"},
                    "Initial scene lifecycle did not run");

            scenes.requestScene("second");
            require(scenes.active() == first && events.size() == 2, "Scene changed during a request");
            scenes.requestScene("third");
            require(scenes.applyPendingChange() && scenes.activeName() == "third", "Last scene request did not win");
            require(events == std::vector<std::string>{"first:construct", "first:enter", "third:construct",
                    "first:exit", "first:destroy", "third:enter"}, "Scene lifecycle order is incorrect");
            const auto count = events.size();
            scenes.requestScene("second");
            scenes.requestScene("third");
            require(!scenes.applyPendingChange() && events.size() == count, "Selecting the current scene recreated it");

            scenes.registerScene("broken", []() -> std::unique_ptr<Scene> { throw std::runtime_error("Load failure"); });
            scenes.registerScene("null", [] { return std::unique_ptr<Scene>{}; });
            const auto* third = scenes.active();
            for (const auto name : {"broken", "null"})
            {
                scenes.requestScene(name);
                requireFailure([&] { scenes.applyPendingChange(); }, "Failed scene factory was accepted");
                require(scenes.active() == third && scenes.activeName() == "third" && events.size() == count,
                        "Failed scene factory destroyed the previous scene");
                require(!scenes.applyPendingChange(), "Failed request was retried automatically");
            }
            std::string loadError;
            scenes.requestScene("broken", [&](const std::exception& error) { loadError = error.what(); });
            require(!scenes.applyPendingChange() && loadError == "Load failure",
                    "Handled factory failure did not report the error");
            require(scenes.active() == third && scenes.activeName() == "third" && events.size() == count,
                    "Handled factory failure changed the active scene");
            scenes.clear();
            require(!scenes.active() && scenes.activeName().empty(), "Cleared scene remained active");
            require(events[events.size() - 2] == "third:exit" && events.back() == "third:destroy",
                    "Clear skipped scene cleanup");
            scenes.requestScene("first");
            scenes.applyPendingChange();
            scenes.requestScene("second");
        }
        require(events[events.size() - 2] == "first:exit" && events.back() == "first:destroy",
                "Manager destructor skipped active scene cleanup");
        for (const auto& event : events) require(event != "second:construct", "Shutdown constructed a pending scene");
    }
}

int main()
{
    try
    {
        transitions();
        std::cout << "Deferred scene changes, lifecycle order, registration, failure, and cleanup passed\n";
        return EXIT_SUCCESS;
    }
    catch (const std::exception& error)
    {
        std::cerr << error.what() << '\n';
        return EXIT_FAILURE;
    }
}
