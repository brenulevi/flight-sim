#include "game.h"

#include <memory>
#include <stdexcept>

#include "net/udp_socket.h"
#include "scene/scene_manager.h"
#include "scenes/flight_scene.h"
#include "scenes/main_menu_scene.h"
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
            UdpEndpoint::parse(address, port);
        }
        else throw std::invalid_argument("Usage: mine-flight [--sandbox | --host [port] | --join <IPv4> [port]]");
    }

    return {
        .application = {.width = 800, .height = 600, .title = "MineFlight"},
        .initialScene = std::string(sandbox ? sandboxSceneId : arguments.empty() ? mainMenuSceneId : flightSceneId),
        .registerScenes = [mode, address, port](SceneManager& scenes) {
            struct Launch
            {
                FlightWorldMode mode;
                std::string address;
                std::uint16_t port;
                MainMenuSettings menu;
            };
            auto launch = std::make_shared<Launch>(Launch{mode, address, port,
                {address.empty() ? "127.0.0.1" : address, std::to_string(port)}});
            scenes.registerScene(std::string(mainMenuSceneId), [launch] {
                return std::make_unique<MainMenuScene>(launch->menu,
                    [launch](FlightWorldMode selectedMode, const std::string& selectedAddress, std::uint16_t selectedPort) {
                        launch->mode = selectedMode;
                        launch->address = selectedAddress;
                        launch->port = selectedPort;
                    });
            });
            scenes.registerScene(std::string(flightSceneId), [launch] {
                return std::make_unique<FlightScene>(launch->mode, launch->address, launch->port);
            });
            scenes.registerScene(std::string(sandboxSceneId), [] { return std::make_unique<SandboxScene>(); });
        },
    };
}
