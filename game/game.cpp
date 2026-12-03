#include "game.h"

#include <memory>
#include <stdexcept>

#include "flight/aircraft_blueprint.h"
#include "net/udp_socket.h"
#include "scene/scene_manager.h"
#include "scenes/aircraft_editor_scene.h"
#include "scenes/flight_scene.h"
#include "scenes/main_menu_scene.h"
#include "scenes/sandbox_scene.h"
#include "scenes/scene_ids.h"

GameConfig configureGame(std::span<const std::string_view> arguments)
{
    WorldMode mode = WorldMode::offline;
    auto initialScene = arguments.empty() ? mainMenuSceneId : flightSceneId;
    bool runwayStart = false;
    std::string address;
    auto port = flightDefaultPort;
    if (!arguments.empty())
    {
        const auto command = arguments.front();
        if (command == "--sandbox" && arguments.size() == 1) initialScene = sandboxSceneId;
        else if (command == "--editor" && arguments.size() == 1) initialScene = aircraftEditorSceneId;
        else if (command == "--runway" && arguments.size() == 1) runwayStart = true;
        else if (command == "--host" && arguments.size() <= 2)
        {
            mode = WorldMode::host;
            if (arguments.size() == 2) port = parseFlightPort(arguments[1]);
        }
        else if (command == "--join" && (arguments.size() == 2 || arguments.size() == 3))
        {
            mode = WorldMode::client;
            address = arguments[1];
            if (arguments.size() == 3) port = parseFlightPort(arguments[2]);
            UdpEndpoint::parse(address, port);
        }
        else throw std::invalid_argument("Usage: mine-flight [--runway | --editor | --sandbox | --host [port] | --join <IPv4> [port]]");
    }

    return {
        .application = {.width = 800, .height = 600, .title = "MineFlight"},
        .initialScene = std::string(initialScene),
        .registerScenes = [mode, address, port, runwayStart](SceneManager& scenes) {
            struct Launch
            {
                WorldMode mode;
                std::string address;
                std::uint16_t port;
                bool runwayStart;
                MainMenuSettings menu;
            };
            auto launch = std::make_shared<Launch>(Launch{mode, address, port, runwayStart,
                {address.empty() ? "127.0.0.1" : address, std::to_string(port)}});
            scenes.registerScene(std::string(mainMenuSceneId), [launch] {
                return std::make_unique<MainMenuScene>(launch->menu,
                    [launch](WorldMode selectedMode, const std::string& selectedAddress, std::uint16_t selectedPort) {
                        launch->mode = selectedMode;
                        launch->address = selectedAddress;
                        launch->port = selectedPort;
                        launch->runwayStart = false;
                    });
            });
            scenes.registerScene(std::string(flightSceneId), [launch] {
                return std::make_unique<FlightScene>(launch->mode, launch->address, launch->port, launch->runwayStart);
            });
            auto blueprint = std::make_shared<AircraftBlueprint>();
            scenes.registerScene(std::string(aircraftEditorSceneId), [blueprint] {
                return std::make_unique<AircraftEditorScene>(blueprint);
            });
            scenes.registerScene(std::string(aircraftTestFlightSceneId), [blueprint] {
                return std::make_unique<FlightScene>(WorldMode::offline, std::string_view{}, flightDefaultPort, false,
                                                     blueprint.get());
            });
            scenes.registerScene(std::string(sandboxSceneId), [] { return std::make_unique<SandboxScene>(); });
        },
    };
}
