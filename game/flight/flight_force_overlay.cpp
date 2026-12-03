#include "flight_force_overlay.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <optional>
#include <string>
#include <glm/geometric.hpp>
#include <glm/trigonometric.hpp>

#include "landing_gear.h"
#include "rendering/render_view.h"
#include "ui/ui_canvas.h"

namespace
{
    constexpr float gravity = 9.81f;
    // Arrow lengths: the airplane's weight draws 3 m long; wing strips are magnified so
    // the spanwise lift distribution stays readable.
    constexpr float weightLength = 3.0f;
    constexpr float stripMagnification = 4.0f;

    constexpr glm::vec4 liftColor{0.35f, 0.95f, 1.0f, 0.95f};
    constexpr glm::vec4 dragColor{1.0f, 0.35f, 0.35f, 0.95f};
    constexpr glm::vec4 thrustColor{1.0f, 0.62f, 0.20f, 1.0f};
    constexpr glm::vec4 weightColor{1.0f, 0.85f, 0.25f, 1.0f};
    constexpr glm::vec4 gearColor{0.62f, 0.72f, 1.0f, 1.0f};
    constexpr glm::vec4 netColor{1.0f, 1.0f, 1.0f, 1.0f};
    constexpr glm::vec4 velocityColor{0.45f, 1.0f, 0.45f, 0.9f};
    constexpr glm::vec4 panel{0.02f, 0.05f, 0.07f, 0.78f};
    constexpr glm::vec4 ink{0.88f, 0.95f, 0.96f, 1.0f};
    constexpr glm::vec4 muted{0.58f, 0.73f, 0.76f, 1.0f};
}

void FlightForceOverlay::build(UiCanvas& canvas, const RenderView& view, const BodyState& body, const Aircraft& aircraft,
                               const Terrain& terrain) const
{
    if (aircraft.obliterated || view.width <= 0 || view.height <= 0) return;
    const float scale = std::min({view.width / 520.0f, view.height / 600.0f, 1.75f});
    const glm::vec2 size{view.width / scale, view.height / scale};
    canvas.setSize(size);

    // Zero elapsed time keeps the control surfaces where they are.
    FlightForceSamples samples;
    const auto forces = calculateFlightForces(body, aircraft, 0.0f, &samples);
    auto copy = aircraft;
    const auto gear = LandingGear::calculate(terrain, body, copy);

    const float weight = std::max(aircraft.currentMass, 0.1f) * gravity;
    const float metersPerNewton = weightLength / weight;
    const auto viewProjection = view.viewProjection();
    const auto project = [&](glm::vec3 point) -> std::optional<glm::vec2> {
        const auto clip = viewProjection * glm::vec4{point, 1.0f};
        if (clip.w <= 0.05f) return std::nullopt;
        return size * (glm::vec2{0.5f} + glm::vec2{0.5f, -0.5f} * glm::vec2(clip) / clip.w);
    };
    const auto arrow = [&](glm::vec3 from, glm::vec3 force, float magnification, glm::vec4 color, float width) {
        const float magnitude = glm::length(force);
        if (magnitude < 1.0f) return;
        const float length = std::min(magnitude * metersPerNewton * magnification, 12.0f);
        const auto start = project(from), end = project(from + force * (length / magnitude));
        if (!start || !end || glm::distance(*start, *end) < 1.5f) return;
        const auto axis = glm::normalize(*end - *start);
        const glm::vec2 side{-axis.y, axis.x};
        canvas.line(*start, *end, width, color);
        const float head = std::min(8.0f, glm::distance(*start, *end) * 0.5f);
        const auto base = *end - axis * head;
        canvas.triangle(*end, base + side * head * 0.45f, base - side * head * 0.45f, color);
    };
    const auto label = [&](glm::vec3 point, const char* text, glm::vec4 color) {
        if (const auto p = project(point)) canvas.text(*p + glm::vec2{6, -4}, text, 1.1f, color);
    };

    glm::vec3 lift{0}, drag{0};
    for (const auto& strip : samples.wingLift)
    {
        arrow(strip.point, strip.force, stripMagnification, liftColor, 1.6f);
        arrow(strip.point, strip.drag, stripMagnification, dragColor, 1.2f);
        lift += strip.force;
        drag += strip.drag;
    }
    drag += samples.body.drag;
    arrow(samples.body.point, samples.body.drag, stripMagnification, dragColor, 2.0f);
    glm::vec3 thrust{0};
    for (const auto& engine : samples.engines)
    {
        arrow(engine.point, engine.force, 1.0f, thrustColor, 2.6f);
        thrust += engine.force;
    }

    const auto center = samples.centerOfMass;
    const glm::vec3 gravityForce{0, -weight, 0};
    arrow(center, gravityForce, 1.0f, weightColor, 2.6f);
    label(center + gravityForce * metersPerNewton, "W", weightColor);
    if (glm::length(gear.force) > 1.0f)
    {
        // Gear loads act at the wheels in contact; draw their resultant from their middle.
        glm::vec3 contact{0};
        int touching = 0;
        for (std::size_t i = 0; i < aircraft.wheelCount; ++i)
            if (gear.compression[i] > 0)
            {
                contact += body.transform.position + body.transform.rotation * aircraft.gearHubs[i];
                ++touching;
            }
        arrow(touching ? contact / static_cast<float>(touching) : center, gear.force, 1.0f, gearColor, 2.6f);
    }
    const auto net = forces.force + gravityForce + gear.force;
    arrow(center, net, 1.0f, netColor, 3.0f);
    label(center + net * metersPerNewton, "NET", netColor);
    const float speed = glm::length(body.linearVelocity);
    if (speed > 1.0f) arrow(center, body.linearVelocity / speed * weight * 0.8f, 1.0f, velocityColor, 1.4f);
    if (const auto p = project(center))
    {
        canvas.circle(*p, 6, 2.0f, weightColor, 16);
        canvas.text(*p + glm::vec2{-24, 4}, "CG", 1.1f, weightColor);
    }

    // Readout: totals in body axes and moments about the center of mass.
    const auto inverse = glm::conjugate(body.transform.rotation);
    const auto moment = inverse * forces.torque;
    const glm::vec2 corner{12, 120};
    canvas.rectangle(corner - glm::vec2{8, 8}, {196, 262}, panel);
    float y = corner.y;
    char text[64];
    const auto row = [&](glm::vec4 color, const char* format, auto... values) {
        std::snprintf(text, sizeof(text), format, values...);
        canvas.text({corner.x, y}, text, 1.15f, color);
        y += 17;
    };
    row(ink, "FORCES  F5");
    row(muted, "ARROW %.0f M = WEIGHT", weightLength);
    row(muted, "STRIPS x%.0f", stripMagnification);
    y += 4;
    row(liftColor, "LIFT    %6.2f KN", glm::length(lift) / 1000);
    row(dragColor, "DRAG    %6.2f KN", glm::length(drag) / 1000);
    row(thrustColor, "THRUST  %6.2f KN", glm::length(thrust) / 1000);
    row(weightColor, "WEIGHT  %6.2f KN", weight / 1000);
    row(gearColor, "GEAR    %6.2f KN", glm::length(gear.force) / 1000);
    row(netColor, "NET     %6.2f KN", glm::length(net) / 1000);
    row(netColor, "LOAD    %+6.2f G", forces.telemetry.loadFactor);
    y += 4;
    row(ink, "PITCH   %+6.2f KNM", moment.x / 1000);
    row(ink, "ROLL    %+6.2f KNM", -moment.z / 1000);
    row(ink, "YAW     %+6.2f KNM", -moment.y / 1000);
    const auto local = inverse * body.linearVelocity;
    const float sideslip = speed > 1.0f ? glm::degrees(std::asin(std::clamp(local.x / speed, -1.0f, 1.0f))) : 0.0f;
    row(muted, "AOA %+.1f  BETA %+.1f", glm::degrees(forces.telemetry.angleOfAttack), sideslip);
}
