#include "flight_target_hud.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <string_view>

#include "flight_model.h"
#include "ui/ui_canvas.h"

namespace
{
    constexpr glm::vec4 blue{0.45f, 0.85f, 1.0f, 1};
    constexpr glm::vec4 red{1.0f, 0.24f, 0.20f, 1};
    constexpr glm::vec4 shadow{0.018f, 0.025f, 0.035f, 0.9f};

    void text(UiCanvas& canvas, glm::vec2 point, std::string_view value, float scale, glm::vec4 color)
    {
        canvas.text(point + glm::vec2{1, 1}, value, scale, shadow);
        canvas.text(point, value, scale, color);
    }

    void line(UiCanvas& canvas, glm::vec2 a, glm::vec2 b, glm::vec4 color)
    {
        canvas.line(a, b, 3.4f, shadow);
        canvas.line(a, b, 1.4f, color);
    }
}

void FlightTargetHud::build(UiCanvas& canvas, const RenderView& view, const entt::registry& entities,
                            entt::entity observer, const std::optional<FlightTargetInfo>& target) const
{
    if (view.width <= 0 || view.height <= 0 || !entities.valid(observer) || !entities.all_of<Transform>(observer)) return;
    const float scale = std::min({view.width / 520.0f, view.height / 600.0f, 1.75f});
    const glm::vec2 size{view.width / scale, view.height / scale};
    canvas.setSize(size);
    const auto matrix = view.viewProjection();
    const auto aircraft = entities.view<const Aircraft, const Transform>();
    for (const auto entity : aircraft)
    {
        const auto& state = aircraft.get<const Aircraft>(entity);
        if (entity == observer || state.crashed || state.obliterated) continue;
        const bool locked = target && target->entity == entity;
        const auto clip = matrix * glm::vec4{aircraft.get<const Transform>(entity).position, 1};
        const bool visible = clip.w > 0.001f && std::abs(clip.x) <= clip.w && std::abs(clip.y) <= clip.w;
        if (!visible && !locked) continue;
        auto ndc = glm::vec2{clip} / std::max(std::abs(clip.w), 0.001f);
        if (!visible)
        {
            const float extent = std::max(std::abs(ndc.x), std::abs(ndc.y));
            ndc = extent > 0.001f ? ndc / extent * 0.9f : glm::vec2{0.9f, 0};
        }
        const glm::vec2 point = glm::vec2{1 + ndc.x, 1 - ndc.y} * size * 0.5f;
        const auto color = locked ? red : blue;
        if (locked)
        {
            // Open corners leave the aircraft silhouette visible inside the tracking box.
            for (const float x : {-1.0f, 1.0f}) for (const float y : {-1.0f, 1.0f})
            {
                const auto corner = point + glm::vec2{x, y} * 18.0f;
                line(canvas, corner, corner - glm::vec2{x * 9, 0}, color);
                line(canvas, corner, corner - glm::vec2{0, y * 9}, color);
            }
            if (!visible)
            {
                const auto direction = glm::normalize(point - size * 0.5f);
                const glm::vec2 across{-direction.y, direction.x};
                canvas.triangle(point + direction * 11.0f, point - direction * 3.0f + across * 5.0f,
                                point - direction * 3.0f - across * 5.0f, color);
            }
        }
        else canvas.circle(point, 12, 1.4f, color, 4);
        char label[48];
        const float range = glm::distance(aircraft.get<const Transform>(entity).position, entities.get<Transform>(observer).position);
        std::snprintf(label, sizeof(label), "%s %.2f KM", locked ? (visible ? "LOCK" : "OFFSCREEN") : (entities.all_of<PlayerAircraft>(entity) ? "PILOT" : "AI"),
                      range / 1000.0f);
        auto labelPoint = point + glm::vec2{23, -5};
        labelPoint.x = std::clamp(labelPoint.x, 12.0f, size.x - canvas.measureText(label, 1.3f).x - 12);
        labelPoint.y = std::clamp(labelPoint.y, 12.0f, size.y - 24);
        text(canvas, labelPoint, label, 1.3f, color);
    }

    if (!target)
    {
        text(canvas, {20, size.y - 24}, "MMB: DESIGNATE TARGET", 1.2f, blue);
        return;
    }
    const glm::vec2 panel{size.x - 248, size.y - 177};
    canvas.rectangle(panel, {228, 148}, {0.07f, 0.012f, 0.016f, 0.76f});
    line(canvas, panel, panel + glm::vec2{228, 0}, red);
    text(canvas, panel + glm::vec2{12, 10}, "TARGET LOCKED", 1.7f, red);
    text(canvas, panel + glm::vec2{12, 29}, "AIRCRAFT", 1.2f, red);
    const std::array values{target->range / 1000.0f, target->speed * 3.6f, target->altitudeAgl, target->closingSpeed};
    constexpr std::array formats{"RANGE    %.2f KM", "SPEED    %.0f KM/H", "ALT      %.0f M AGL", "CLOSING  %+.1f M/S"};
    for (std::size_t i = 0; i < values.size(); ++i)
    {
        char value[48];
        std::snprintf(value, sizeof(value), formats[i], values[i]);
        text(canvas, panel + glm::vec2{12, 49 + i * 18.0f}, value, 1.35f, red);
    }
    text(canvas, panel + glm::vec2{12, 129}, "MMB: RETARGET / RELEASE", 1.0f, red);
}
