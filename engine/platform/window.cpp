#include "window.h"

#include <cstdlib>
#include <iostream>
#include <stdexcept>
#include <string_view>

// Set by the MINE_FLIGHT_PLATFORM CMake option: auto, wayland or x11.
#ifndef ENGINE_DISPLAY_PLATFORM
#define ENGINE_DISPLAY_PLATFORM "auto"
#endif

namespace
{
    bool initializeOn(int platform)
    {
        if (platform != GLFW_ANY_PLATFORM && !glfwPlatformSupported(platform)) return false;
        glfwInitHint(GLFW_PLATFORM, platform);
        return glfwInit() == GLFW_TRUE;
    }
}

bool Window::initializePlatform()
{
    constexpr std::string_view platform = ENGINE_DISPLAY_PLATFORM;
    if constexpr (platform == "x11" || platform == "wayland")
    {
        if (initializeOn(platform == "x11" ? GLFW_PLATFORM_X11 : GLFW_PLATFORM_WAYLAND)) return true;
        std::clog << "Could not open the display on " << platform << "; trying the others\n";
    }
    else
    {
        // GLFW follows XDG_SESSION_TYPE, which some launchers leave unset or set to x11 under
        // a Wayland compositor; ask for Wayland directly and keep X11 as the fallback.
        const char* const wayland = std::getenv("WAYLAND_DISPLAY");
        if (wayland && *wayland && initializeOn(GLFW_PLATFORM_WAYLAND)) return true;
    }
    return initializeOn(GLFW_ANY_PLATFORM);
}

namespace
{
    GLFWwindow* createWindow(int width, int height, const char* title)
    {
        if (!Window::initializePlatform())
        {
            throw std::runtime_error("Could not initialize GLFW");
        }

        glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
        glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 3);
        glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);
#ifdef __APPLE__
        glfwWindowHint(GLFW_OPENGL_FORWARD_COMPAT, GLFW_TRUE);
#endif

        GLFWwindow* window = glfwCreateWindow(width, height, title, nullptr, nullptr);
        if (!window)
        {
            glfwTerminate();
            throw std::runtime_error("Could not create an OpenGL 3.3 window");
        }

        return window;
    }
}

Window::Window(int width, int height, const char* title)
    : handle_(createWindow(width, height, title)), input_(handle_)
{
    glfwMakeContextCurrent(handle_);
    glfwSwapInterval(0);
}

Window::~Window()
{
    glfwDestroyWindow(handle_);
    glfwTerminate();
}

bool Window::shouldClose() const
{
    return glfwWindowShouldClose(handle_) == GLFW_TRUE;
}

void Window::setTitle(const char* title) const
{
    glfwSetWindowTitle(handle_, title);
}

std::pair<int, int> Window::framebufferSize() const
{
    int width = 0;
    int height = 0;
    glfwGetFramebufferSize(handle_, &width, &height);
    return {width, height};
}

std::pair<int, int> Window::contentSize() const
{
    int width = 0;
    int height = 0;
    glfwGetWindowSize(handle_, &width, &height);
    return {width, height};
}

void Window::swapBuffers() const
{
    glfwSwapBuffers(handle_);
}

void Window::pollEvents()
{
    glfwPollEvents();
    input_.update();
}

void Window::waitEvents()
{
    glfwWaitEvents();
    input_.update();
}

void Window::setCursorCaptured(bool captured)
{
    if (captured == cursorCaptured())
    {
        return;
    }

    glfwSetInputMode(handle_, GLFW_CURSOR, captured ? GLFW_CURSOR_DISABLED : GLFW_CURSOR_NORMAL);
    if (glfwRawMouseMotionSupported())
    {
        glfwSetInputMode(handle_, GLFW_RAW_MOUSE_MOTION, captured ? GLFW_TRUE : GLFW_FALSE);
    }
    input_.resetCursor(handle_);
}

bool Window::cursorCaptured() const
{
    return glfwGetInputMode(handle_, GLFW_CURSOR) == GLFW_CURSOR_DISABLED;
}

const Input& Window::input() const
{
    return input_;
}
