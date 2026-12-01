#include "game.h"

#include <algorithm>
#include <memory>

#include "scene/scene_manager.h"
#include "scenes/flight_scene.h"
#include "scenes/sandbox_scene.h"
#include "scenes/scene_ids.h"

GameConfig configureGame(std::span<const std::string_view> arguments)
{
    return {
        .application = {.width = 800, .height = 600, .title = "MineFlight"},
        .initialScene = std::string(std::ranges::find(arguments, "--sandbox") != arguments.end() ?
                                    sandboxSceneId : flightSceneId),
        .registerScenes = [](SceneManager& scenes) {
            scenes.registerScene(std::string(flightSceneId), [] { return std::make_unique<FlightScene>(); });
            scenes.registerScene(std::string(sandboxSceneId), [] { return std::make_unique<SandboxScene>(); });
        },
    };
}
