#include "game.h"

#include <memory>
#include <stdexcept>

#include "net/udp_socket.h"
#include "scene/scene_manager.h"
#include "scenes/flight_scene.h"
#include "scenes/sandbox_scene.h"
#include "scenes/scene_ids.h"

GameConfig configureGame(std::span<const std::string_view> arguments)
{
    FlightWorldMode mode = FlightWorldMode::offline;
    bool sandbox = false;
    std::string address;
    auto port = flightDefaultPort;
    if (!arguments.empty())
    {
        const auto command = arguments.front();
        if (command == "--sandbox" && arguments.size() == 1) sandbox = true;
        else if (command == "--host" && arguments.size() <= 2)
        {
            mode = FlightWorldMode::host;
            if (arguments.size() == 2) port = parseFlightPort(arguments[1]);
        }
        else if (command == "--join" && (arguments.size() == 2 || arguments.size() == 3))
        {
            mode = FlightWorldMode::client;
            address = arguments[1];
            if (arguments.size() == 3) port = parseFlightPort(arguments[2]);
            FlightEndpoint::parse(address, port);
        }
        else throw std::invalid_argument("Usage: mine-flight [--sandbox | --host [port] | --join <IPv4> [port]]");
    }

    return {
        .application = {.width = 800, .height = 600, .title = "MineFlight"},
        .initialScene = std::string(sandbox ? sandboxSceneId : flightSceneId),
        .registerScenes = [mode, address, port](SceneManager& scenes) {
            scenes.registerScene(std::string(flightSceneId), [mode, address, port] {
                return std::make_unique<FlightScene>(mode, address, port);
            });
            scenes.registerScene(std::string(sandboxSceneId), [] { return std::make_unique<SandboxScene>(); });
        },
    };
}
