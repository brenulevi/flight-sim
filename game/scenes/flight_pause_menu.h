#pragma once

#include "ui/ui_controls.h"

class UiCanvas;
struct RenderView;
struct SceneUpdate;

class FlightPauseMenu
{
public:
    enum class Action { none, resume, disconnect };

    bool open() const { return open_; }
    Action update(const SceneUpdate& frame);
    void draw(UiCanvas& canvas, const RenderView& view, bool multiplayer, bool hosting) const;

private:
    bool open_ = false;
    Action focused_ = Action::resume;
    Action hovered_ = Action::none;
    UiClick<Action> click_;
};
