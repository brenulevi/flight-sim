#include "window.h"

#include <stdexcept>

namespace
{
    GLFWwindow* createWindow(int width, int height, const char* title)
    {
        if (!glfwInit())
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
