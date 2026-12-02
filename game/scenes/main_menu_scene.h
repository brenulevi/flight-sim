#pragma once

#include <cstdint>
#include <functional>
#include <string>

#include "scene/scene.h"

enum class FlightWorldMode;

struct MainMenuSettings
{
    std::string address = "127.0.0.1";
    std::string port;
};

class MainMenuScene final : public Scene
{
public:
    using SetFlight = std::function<void(FlightWorldMode, const std::string&, std::uint16_t)>;

    MainMenuScene(MainMenuSettings& settings, SetFlight setFlight);
    void update(const SceneUpdate& frame) override;
    std::string status() const override { return "MineFlight | Main Menu"; }

private:
    enum class Page { home, host, join };
    enum class Control { none, offline, host, join, address, port, launch, back };
    struct Item;

    std::span<const Item> items() const;
    void focus(Control control);
    void activate(Control control, SceneManager& scenes);
    void edit(const Input& input);
    void draw(UiCanvas& canvas, const RenderView& view) const;

    MainMenuSettings& settings_;
    SetFlight setFlight_;
    Page page_ = Page::home;
    Control focused_ = Control::offline;
    Control hovered_ = Control::none;
    Control pressed_ = Control::none;
    std::size_t caret_ = 0;
    bool selectAll_ = false;
    std::string error_;
};
