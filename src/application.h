#pragma once

#include <memory>

#include "window.h"
#include "rendering/renderer.h"

class Application {
public:
    Application();

    void run(bool showSandbox = false);

private:
    std::unique_ptr<Window> window_;
    std::unique_ptr<Renderer> renderer_;
};
