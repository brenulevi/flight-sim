#pragma once

#include <array>
#include <string>
#include <string_view>

#include <GLFW/glfw3.h>
#include <glm/vec2.hpp>

class Input
{
public:
    struct ButtonState
    {
        bool down = false;
        bool pressed = false;
        bool released = false;
    };

    // Both edges can be true if a button changes state twice between frames.
    ButtonState key(int key) const;
    ButtonState mouseButton(int button) const;
    glm::dvec2 cursorPosition() const;
    glm::dvec2 cursorDelta() const;
    glm::dvec2 scrollDelta() const;
    std::u32string_view text() const { return text_; }
    std::string_view clipboardText() const;

private:
    friend class Window;

    explicit Input(GLFWwindow* window);
    Input(const Input&) = delete;
    Input& operator=(const Input&) = delete;

    void update();
    void resetCursor(GLFWwindow* window);
    void moveCursor(double x, double y);

    struct State
    {
        std::array<ButtonState, GLFW_KEY_LAST + 1> keys{};
        std::array<ButtonState, GLFW_MOUSE_BUTTON_LAST + 1> mouseButtons{};
        glm::dvec2 cursorPosition{0.0};
        glm::dvec2 cursorDelta{0.0};
        glm::dvec2 scrollDelta{0.0};
    };

    State frame_;
    State pending_;
    std::u32string text_;
    std::u32string pendingText_;
    bool cursorPositionValid_ = true;
};
