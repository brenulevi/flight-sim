#include "flight_pause_menu.h"

#include <algorithm>
#include <array>
#include <string_view>
#include <utility>

#include "platform/input.h"
#include "scene/scene.h"
#include "ui/ui_canvas.h"

namespace
{
    using Action = FlightPauseMenu::Action;
    struct Button
    {
        Action action;
        glm::vec2 position;
        std::string_view label;
    };

    constexpr glm::vec2 panelSize{412, 258};
    constexpr glm::vec2 buttonSize{364, 42};
    constexpr std::array buttons{
        Button{Action::resume, {24, 91}, "Resume"},
        Button{Action::disconnect, {24, 145}, "Disconnect"},
    };
    constexpr glm::vec4 accent{0.40f, 0.91f, 0.81f, 1.0f};
    constexpr glm::vec4 ink{0.90f, 0.96f, 0.98f, 1.0f};
    constexpr glm::vec4 muted{0.60f, 0.72f, 0.77f, 1.0f};

    float scaleFor(glm::vec2 size)
    {
        return std::min(size.x / 560.0f, size.y / 450.0f);
    }
}

FlightPauseMenu::Action FlightPauseMenu::update(const SceneUpdate& frame)
{
    const auto& input = frame.input;
    if (input.key(GLFW_KEY_ESCAPE).pressed)
    {
        open_ = !open_;
        focused_ = Action::resume;
        hovered_ = pressed_ = Action::none;
        return open_ ? Action::none : Action::resume;
    }
    if (!open_ || frame.inputWidth <= 0 || frame.inputHeight <= 0) return Action::none;

    const glm::vec2 size{frame.inputWidth, frame.inputHeight};
    const auto point = (glm::vec2(input.cursorPosition()) - size * 0.5f) / scaleFor(size) + panelSize * 0.5f;
    const auto hit = std::ranges::find_if(buttons, [point](const Button& button) {
        return glm::all(glm::greaterThanEqual(point, button.position)) &&
               glm::all(glm::lessThan(point, button.position + buttonSize));
    });
    hovered_ = hit != buttons.end() ? hit->action : Action::none;
    if (input.key(GLFW_KEY_TAB).pressed || input.key(GLFW_KEY_UP).pressed || input.key(GLFW_KEY_DOWN).pressed)
        focused_ = focused_ == Action::resume ? Action::disconnect : Action::resume;

    const auto mouse = input.mouseButton(GLFW_MOUSE_BUTTON_LEFT);
    if (mouse.pressed)
    {
        pressed_ = hovered_;
        if (pressed_ != Action::none) focused_ = pressed_;
    }
    Action selected = Action::none;
    if (mouse.released)
    {
        const auto pressed = std::exchange(pressed_, Action::none);
        if (pressed == hovered_) selected = pressed;
    }
    if (input.key(GLFW_KEY_ENTER).pressed || input.key(GLFW_KEY_KP_ENTER).pressed)
        selected = focused_;
    if (selected == Action::resume) open_ = false;
    return selected;
}

void FlightPauseMenu::draw(UiCanvas& canvas, const RenderView& view, bool multiplayer, bool hosting) const
{
    if (!open_) return;
    const glm::vec2 pixels{view.width, view.height};
    const auto size = pixels / scaleFor(pixels);
    canvas.setSize(size);
    const auto origin = (size - panelSize) * 0.5f;
    canvas.rectangle({0, 0}, size, {0.025f, 0.050f, 0.075f, 0.65f});
    canvas.rectangle(origin, panelSize, {0.18f, 0.31f, 0.35f, 1.0f});
    canvas.rectangle(origin + glm::vec2{1}, panelSize - glm::vec2{2}, {0.035f, 0.065f, 0.09f, 1.0f});
    canvas.rectangle(origin, {panelSize.x, 2}, accent);
    canvas.text(origin + glm::vec2{24, 24}, "Pause menu", 3, ink);
    canvas.text(origin + glm::vec2{24, 58}, multiplayer ? "The multiplayer session is still running."
                                                       : "Offline flight is paused.", 1.35f, muted);

    for (const auto& button : buttons)
    {
        const auto position = origin + button.position;
        const bool selected = focused_ == button.action || hovered_ == button.action;
        const auto color = button.action == Action::resume ? accent : glm::vec4{1.0f, 0.68f, 0.58f, 1.0f};
        canvas.rectangle(position, buttonSize, selected ? color : glm::vec4{0.18f, 0.31f, 0.35f, 1.0f});
        canvas.rectangle(position + glm::vec2{1}, buttonSize - glm::vec2{2},
                         selected ? glm::vec4{0.09f, 0.20f, 0.24f, 1.0f} : glm::vec4{0.055f, 0.12f, 0.16f, 1.0f});
        canvas.text(position + glm::vec2{13, 14}, button.label, 2, color);
    }

    canvas.text(origin + glm::vec2{24, 196}, hosting ? "Ends the hosted session for everyone."
                                                     : "Return to the main menu.", 1.35f, muted);
    canvas.text(origin + glm::vec2{24, 228}, "Esc to resume  /  Tab and Enter to select", 1.35f, muted);
}
