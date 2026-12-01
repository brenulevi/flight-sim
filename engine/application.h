#pragma once

#include <memory>
#include <string>

class Window;
class Renderer;
class SceneManager;

struct ApplicationConfig
{
    int width = 800;
    int height = 600;
    std::string title = "Application";
};

class Application
{
public:
    explicit Application(const ApplicationConfig& config = {});
    ~Application();

    SceneManager& scenes();
    // Register factories and request an initial scene before entering the loop.
    void run();

private:
    std::string title_;
    std::unique_ptr<Window> window_;
    std::unique_ptr<Renderer> renderer_;
    // Destroy scene resources before the renderer and window/context.
    std::unique_ptr<SceneManager> scenes_;
};
