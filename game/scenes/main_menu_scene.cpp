#include "main_menu_scene.h"

#include <algorithm>
#include <array>
#include <stdexcept>
#include <utility>

#include "flight/flight_world.h"
#include "net/flight_session.h"
#include "net/udp_socket.h"
#include "platform/input.h"
#include "scene_ids.h"
#include "scene/scene_manager.h"
#include "ui/ui_canvas.h"

namespace
{
    constexpr glm::vec2 designSize{800, 600};
    constexpr glm::vec4 ink{0.90f, 0.96f, 0.98f, 1.0f};
    constexpr glm::vec4 muted{0.60f, 0.72f, 0.77f, 1.0f};
    constexpr glm::vec4 accent{0.40f, 0.91f, 0.81f, 1.0f};
    constexpr glm::vec4 border{0.18f, 0.31f, 0.35f, 1.0f};

    float uiScale(glm::vec2 size)
    {
        return std::min(size.x / designSize.x, size.y / designSize.y);
    }
}

struct MainMenuScene::Item
{
    Control control;
    glm::vec2 position;
    glm::vec2 size;
    std::string_view label;
    std::string_view description{};

    bool contains(glm::vec2 point) const
    {
        return glm::all(glm::greaterThanEqual(point, position)) && glm::all(glm::lessThan(point, position + size));
    }
};

MainMenuScene::MainMenuScene(MainMenuSettings& settings, SetFlight setFlight)
    : settings_(settings), setFlight_(std::move(setFlight))
{
    environment_.sky.color = {0.035f, 0.065f, 0.09f};
    addUiLayer([this](UiCanvas& canvas, const RenderView& view) { draw(canvas, view); });
}

std::span<const MainMenuScene::Item> MainMenuScene::items() const
{
    static constexpr std::array home{
        Item{Control::offline, {180, 220}, {440, 62}, "Play offline", "Fly a local session"},
        Item{Control::host,    {180, 296}, {440, 62}, "Host game", "Start a session others can join"},
        Item{Control::join,    {180, 372}, {440, 62}, "Join server", "Connect to a host or dedicated server"},
    };
    static constexpr std::array host{
        Item{Control::port,   {180, 300}, {440, 46}, "UDP port"},
        Item{Control::launch, {344, 392}, {276, 46}, "Start hosting"},
        Item{Control::back,   {180, 392}, {148, 46}, "Back"},
    };
    static constexpr std::array join{
        Item{Control::address, {180, 300}, {296, 46}, "Server IPv4 address"},
        Item{Control::port,    {492, 300}, {128, 46}, "UDP port"},
        Item{Control::launch,  {344, 392}, {276, 46}, "Connect"},
        Item{Control::back,    {180, 392}, {148, 46}, "Back"},
    };
    if (page_ == Page::join) return join;
    if (page_ == Page::host) return host;
    return home;
}

void MainMenuScene::focus(Control control)
{
    focused_ = control;
    selectAll_ = control == Control::address || control == Control::port;
    if (selectAll_) caret_ = (control == Control::address ? settings_.address : settings_.port).size();
}

void MainMenuScene::activate(Control control, SceneManager& scenes)
{
    error_.clear();
    if (control == Control::host || control == Control::join)
    {
        page_ = control == Control::host ? Page::host : Page::join;
        focus(control == Control::host ? Control::port : Control::address);
        hovered_ = Control::none;
        return;
    }
    if (control == Control::back)
    {
        const auto previousPage = page_;
        page_ = Page::home;
        focus(previousPage == Page::host ? Control::host : Control::join);
        hovered_ = Control::none;
        return;
    }

    auto mode = FlightWorldMode::offline;
    auto port = flightDefaultPort;
    if (control != Control::offline)
    {
        try { port = parseFlightPort(settings_.port); }
        catch (const std::invalid_argument&)
        {
            error_ = "Enter a UDP port from 1 to 65535.";
            focus(Control::port);
            return;
        }
        mode = page_ == Page::host ? FlightWorldMode::host : FlightWorldMode::client;
        if (mode == FlightWorldMode::client)
        {
            try { UdpEndpoint::parse(settings_.address, port); }
            catch (const std::invalid_argument&)
            {
                error_ = "Enter an IPv4 address or localhost.";
                focus(Control::address);
                return;
            }
        }
    }
    setFlight_(mode, settings_.address, port);
    scenes.requestScene(flightSceneId, [this](const std::exception& error) { error_ = error.what(); });
}

void MainMenuScene::edit(const Input& input)
{
    const bool address = focused_ == Control::address;
    auto& value = address ? settings_.address : settings_.port;
    const std::size_t limit = address ? 32 : 12;
    const bool shortcut = input.key(GLFW_KEY_LEFT_CONTROL).down || input.key(GLFW_KEY_RIGHT_CONTROL).down ||
                          input.key(GLFW_KEY_LEFT_SUPER).down || input.key(GLFW_KEY_RIGHT_SUPER).down;
    if (shortcut && input.key(GLFW_KEY_A).pressed) selectAll_ = true;
    if (input.key(GLFW_KEY_LEFT).pressed || input.key(GLFW_KEY_HOME).pressed ||
        input.key(GLFW_KEY_RIGHT).pressed || input.key(GLFW_KEY_END).pressed)
    {
        if (input.key(GLFW_KEY_HOME).pressed) caret_ = 0;
        else if (input.key(GLFW_KEY_END).pressed) caret_ = value.size();
        else if (input.key(GLFW_KEY_LEFT).pressed) caret_ = selectAll_ ? 0 : caret_ - (caret_ > 0);
        else caret_ = selectAll_ ? value.size() : std::min(caret_ + 1, value.size());
        selectAll_ = false;
    }
    const auto eraseSelection = [&] {
        value.clear();
        caret_ = 0;
        selectAll_ = false;
    };
    const auto insert = [&](char32_t character) {
        if (character < 33 || character > 126) return;
        if (selectAll_) eraseSelection();
        if (value.size() < limit) value.insert(caret_++, 1, static_cast<char>(character));
        error_.clear();
    };
    if (input.key(GLFW_KEY_BACKSPACE).pressed || input.key(GLFW_KEY_DELETE).pressed)
    {
        if (selectAll_) eraseSelection();
        else if (input.key(GLFW_KEY_BACKSPACE).pressed && caret_ > 0) value.erase(--caret_, 1);
        else if (input.key(GLFW_KEY_DELETE).pressed && caret_ < value.size()) value.erase(caret_, 1);
        error_.clear();
    }
    if (shortcut && input.key(GLFW_KEY_V).pressed)
    {
        for (const unsigned char character : input.clipboardText())
        {
            insert(character);
            if (value.size() == limit) break;
        }
    }
    else
    {
        for (const auto character : input.text()) insert(character);
    }
}

void MainMenuScene::update(const SceneUpdate& frame)
{
    if (frame.inputWidth <= 0 || frame.inputHeight <= 0) return;
    const auto& input = frame.input;
    const glm::vec2 size{frame.inputWidth, frame.inputHeight};
    const auto point = (glm::vec2(input.cursorPosition()) - size * 0.5f) / uiScale(size) + designSize * 0.5f;
    const auto controls = items();
    const auto hit = std::ranges::find_if(controls, [point](const Item& item) { return item.contains(point); });
    hovered_ = hit == controls.end() ? Control::none : hit->control;

    if (page_ != Page::home && input.key(GLFW_KEY_ESCAPE).pressed)
    {
        activate(Control::back, frame.scenes);
        return;
    }
    if (input.key(GLFW_KEY_TAB).pressed ||
        (page_ == Page::home && (input.key(GLFW_KEY_UP).pressed || input.key(GLFW_KEY_DOWN).pressed)))
    {
        const bool backwards = input.key(GLFW_KEY_UP).pressed || input.key(GLFW_KEY_LEFT_SHIFT).down ||
                               input.key(GLFW_KEY_RIGHT_SHIFT).down;
        const auto current = std::ranges::find(controls, focused_, &Item::control) - controls.begin();
        const auto count = controls.size();
        focus(controls[(current + (backwards ? count - 1 : 1)) % count].control);
    }
    const auto click = input.mouseButton(GLFW_MOUSE_BUTTON_LEFT);
    if (click.pressed)
    {
        pressed_ = hovered_;
        if (hovered_ != Control::none) focus(hovered_);
    }
    const bool editing = focused_ == Control::address || focused_ == Control::port;
    if (editing) edit(input);
    if (click.released)
    {
        const auto selected = std::exchange(pressed_, Control::none);
        if (selected == hovered_ && selected != Control::none && selected != Control::address && selected != Control::port)
        {
            activate(selected, frame.scenes);
            return;
        }
    }
    if (input.key(GLFW_KEY_ENTER).pressed || input.key(GLFW_KEY_KP_ENTER).pressed)
        activate(editing ? Control::launch : focused_, frame.scenes);
}

void MainMenuScene::draw(UiCanvas& canvas, const RenderView& view) const
{
    const glm::vec2 pixels{view.width, view.height};
    const auto size = pixels / uiScale(pixels);
    canvas.setSize(size);
    const auto origin = (size - designSize) * 0.5f;
    const auto panel = [&](glm::vec2 position, glm::vec2 dimensions, glm::vec4 color) {
        canvas.rectangle(origin + position, dimensions, color);
    };
    const auto label = [&](glm::vec2 position, std::string_view text, float scale, glm::vec4 color) {
        canvas.text(origin + position, text, scale, color);
    };
    const auto centered = [&](float y, std::string_view text, float scale, glm::vec4 color) {
        label({(designSize.x - canvas.measureText(text, scale).x) * 0.5f, y}, text, scale, color);
    };

    // Faint pitch markings echo the in-flight HUD.
    const glm::vec4 guide{0.13f, 0.26f, 0.31f, 1.0f};
    for (float y : {252.0f, 326.0f, 400.0f})
    {
        panel({80, y}, {56, 1}, guide);
        panel({664, y}, {56, 1}, guide);
    }
    panel({180, 86}, {440, 2}, border);
    panel({375, 86}, {50, 2}, accent);
    centered(115, "Mine Flight", 5.0f, ink);
    if (page_ != Page::home)
    {
        const bool host = page_ == Page::host;
        label({180, 209}, host ? "Host game" : "Join server", 2.6f, ink);
        label({180, 242}, host ? "Share your IPv4 address and UDP port."
                              : "Use the server's IPv4 address or localhost.", 1.45f, muted);
    }
    for (const auto& item : items())
    {
        const bool focused = focused_ == item.control;
        const bool highlighted = focused || hovered_ == item.control;
        const bool field = item.control == Control::address || item.control == Control::port;
        const bool primary = item.control == Control::launch;
        panel(item.position, item.size, highlighted ? accent : border);
        panel(item.position + glm::vec2{1}, item.size - glm::vec2{2},
              primary ? glm::vec4{0.14f, 0.37f, 0.35f, 1.0f} :
              highlighted ? glm::vec4{0.09f, 0.20f, 0.24f, 1.0f} : glm::vec4{0.055f, 0.12f, 0.16f, 1.0f});
        if (field)
        {
            label(item.position - glm::vec2{0, 20}, item.label, 1.35f, muted);
            const auto& value = item.control == Control::address ? settings_.address : settings_.port;
            const auto position = item.position + glm::vec2{12, 17};
            constexpr float scale = 1.4f;
            if (focused && selectAll_ && !value.empty())
                panel(position - glm::vec2{2, 4}, {canvas.measureText(value, scale).x + 4, 18}, {0.21f, 0.41f, 0.42f, 1.0f});
            label(position, value, scale, ink);
            if (focused && (!selectAll_ || value.empty()))
                panel(position + glm::vec2{6 * scale * caret_, -3}, {1, 16}, accent);
        }
        else
        {
            const bool home = !item.description.empty();
            label(item.position + glm::vec2{16, home ? 12 : 16}, item.label, 2.0f, ink);
            if (home) label(item.position + glm::vec2{16, 36}, item.description, 1.35f, muted);
            if (item.control != Control::back)
                label(item.position + glm::vec2{item.size.x - 30, home ? 23 : 16}, ">", 2.0f, accent);
        }
    }
    if (!error_.empty())
    {
        constexpr std::size_t columns = 52;
        const std::string_view message{error_};
        float y = 459;
        for (std::size_t start = 0; start < message.size() && y < 506; start += columns, y += 16)
            label({180, y}, message.substr(start, columns), 1.35f, {1.0f, 0.58f, 0.47f, 1.0f});
    }
    panel({180, 518}, {440, 1}, border);
    centered(536, page_ == Page::home ? "Tab or arrows to move  /  Enter to select"
                                    : "Tab to move  /  Enter to launch  /  Esc to go back", 1.35f, muted);
}
