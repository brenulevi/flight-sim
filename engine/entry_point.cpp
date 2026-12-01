#include "game.h"

#include <cstdlib>
#include <exception>
#include <iostream>
#include <stdexcept>
#include <vector>

#include "scene/scene_manager.h"

int main(int argc, char* argv[])
{
    std::string title = "Application";
    try
    {
        std::vector<std::string_view> arguments;
        for (int i = 1; i < argc; ++i) arguments.emplace_back(argv[i]);
        const auto config = configureGame(arguments);
        title = config.application.title;
        if (!config.registerScenes) throw std::invalid_argument("Game must register its scenes");
        Application application(config.application);
        config.registerScenes(application.scenes());
        application.scenes().requestScene(config.initialScene);
        application.run();
        return EXIT_SUCCESS;
    }
    catch (const std::exception& error)
    {
        std::cerr << title << ": " << error.what() << '\n';
        return EXIT_FAILURE;
    }
}
