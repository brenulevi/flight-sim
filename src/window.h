#pragma once

#include <utility>

#include "input.h"

class Window {
public:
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
