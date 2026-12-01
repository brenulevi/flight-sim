#pragma once

#include <functional>
#include <span>
#include <string>
#include <string_view>

#include "application.h"

class SceneManager;

struct GameConfig
{
    ApplicationConfig application;
    std::string initialScene;
    std::function<void(SceneManager&)> registerScenes;
};

// Implemented by the game. This runs before OpenGL initialization, so register
// lazy scene factories rather than constructing scenes or GPU resources here.
GameConfig configureGame(std::span<const std::string_view> arguments);
