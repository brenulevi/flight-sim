#pragma once

#include <utility>

#include "input.h"

class Window {
public:
    // Initializes GLFW on Wayland whenever a Wayland compositor is reachable, falling back
    // to X11 (or the platform's only backend) otherwise. The MINE_FLIGHT_PLATFORM CMake
    // option can choose x11 or wayland instead. Returns false when no display works.
    // Windows call it themselves; call it first to use GLFW before creating one.
    static bool initializePlatform();

    Window(int width, int height, const char* title);
    ~Window();

    Window(const Window&) = delete;
    Window& operator=(const Window&) = delete;

    bool shouldClose() const;
    void setTitle(const char* title) const;
    std::pair<int, int> framebufferSize() const;
    std::pair<int, int> contentSize() const;
    void swapBuffers() const;
    void pollEvents();
    void waitEvents();
    void setCursorCaptured(bool captured);
    bool cursorCaptured() const;
    const Input& input() const;

private:
    GLFWwindow* handle_;
    Input input_;
};
