#include "input.h"

#include <cstddef>

namespace
{
    Input& windowInput(GLFWwindow* window)
    {
        return *static_cast<Input*>(glfwGetWindowUserPointer(window));
    }

    template <std::size_t Size>
    void recordButton(std::array<Input::ButtonState, Size>& buttons, int code, int action)
    {
        if (code < 0 || static_cast<std::size_t>(code) >= Size)
        {
            return;
        }

        auto& button = buttons[code];
        if (action == GLFW_PRESS && !button.down)
        {
            button.down = true;
            button.pressed = true;
        }
        else if (action == GLFW_RELEASE && button.down)
        {
            button.down = false;
            button.released = true;
        }
    }

    template <std::size_t Size>
    Input::ButtonState readButton(const std::array<Input::ButtonState, Size>& buttons, int code)
    {
        if (code < 0 || static_cast<std::size_t>(code) >= Size)
        {
            return {};
        }

        return buttons[code];
    }
}

Input::Input(GLFWwindow* window)
{
    resetCursor(window);

    glfwSetWindowUserPointer(window, this);
    glfwSetKeyCallback(window, [](GLFWwindow* handle, int key, int, int action, int) {
        recordButton(windowInput(handle).pending_.keys, key, action);
    });
    glfwSetCharCallback(window, [](GLFWwindow* handle, unsigned int codepoint) {
        windowInput(handle).pendingText_.push_back(static_cast<char32_t>(codepoint));
    });
    glfwSetMouseButtonCallback(window, [](GLFWwindow* handle, int button, int action, int) {
        recordButton(windowInput(handle).pending_.mouseButtons, button, action);
    });
    glfwSetCursorPosCallback(window, [](GLFWwindow* handle, double x, double y) {
        windowInput(handle).moveCursor(x, y);
    });
    glfwSetScrollCallback(window, [](GLFWwindow* handle, double x, double y) {
        windowInput(handle).pending_.scrollDelta += glm::dvec2{x, y};
    });
    glfwSetWindowFocusCallback(window, [](GLFWwindow* handle, int) {
        // GLFW releases held keys and buttons when the window loses focus.
        auto& input = windowInput(handle);
        input.cursorPositionValid_ = false;
        input.pending_.cursorDelta = glm::dvec2{0.0};
    });
}

Input::ButtonState Input::key(int key) const
{
    return readButton(frame_.keys, key);
}

Input::ButtonState Input::mouseButton(int button) const
{
    return readButton(frame_.mouseButtons, button);
}

glm::dvec2 Input::cursorPosition() const
{
    return frame_.cursorPosition;
}

glm::dvec2 Input::cursorDelta() const
{
    return frame_.cursorDelta;
}

glm::dvec2 Input::scrollDelta() const
{
    return frame_.scrollDelta;
}

std::string_view Input::clipboardText() const
{
    if (const auto* text = glfwGetClipboardString(nullptr)) return text;
    return {};
}

void Input::update()
{
    // Publish one snapshot after GLFW finishes delivering the event batch.
    frame_ = pending_;
    text_.swap(pendingText_);
    pendingText_.clear();
    for (auto& key : pending_.keys)
    {
        key.pressed = false;
        key.released = false;
    }
    for (auto& button : pending_.mouseButtons)
    {
        button.pressed = false;
        button.released = false;
    }
    pending_.cursorDelta = glm::dvec2{0.0};
    pending_.scrollDelta = glm::dvec2{0.0};
}

void Input::resetCursor(GLFWwindow* window)
{
    glfwGetCursorPos(window, &pending_.cursorPosition.x, &pending_.cursorPosition.y);
    frame_.cursorPosition = pending_.cursorPosition;
    pending_.cursorDelta = glm::dvec2{0.0};
    frame_.cursorDelta = glm::dvec2{0.0};
    cursorPositionValid_ = true;
}

void Input::moveCursor(double x, double y)
{
    const glm::dvec2 position{x, y};
    if (cursorPositionValid_)
    {
        pending_.cursorDelta += position - pending_.cursorPosition;
    }

    pending_.cursorPosition = position;
    cursorPositionValid_ = true;
}
