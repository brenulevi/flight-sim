#pragma once

#include "flight_targeting.h"
#include "rendering/render_view.h"

class UiCanvas;

class FlightTargetHud
{
public:
    void build(UiCanvas& canvas, const RenderView& view, const entt::registry& entities,
               entt::entity observer, const std::optional<FlightTargetInfo>& target) const;
};
