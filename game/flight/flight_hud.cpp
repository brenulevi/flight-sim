#include "flight_hud.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <optional>
#include <span>
#include <string_view>

#include <glm/geometric.hpp>
#include <glm/gtc/constants.hpp>
#include <glm/trigonometric.hpp>

#include "flight_model.h"
#include "ui/ui_canvas.h"

namespace
{
    constexpr glm::vec4 phosphor{0.54f, 1.0f, 0.37f, 1.0f};
    constexpr glm::vec4 scaleColor{0.44f, 0.91f, 0.32f, 0.90f};
    constexpr glm::vec4 shadow{0.018f, 0.055f, 0.025f, 0.80f};
    constexpr glm::vec4 glass{0.016f, 0.065f, 0.027f, 0.46f};
    constexpr glm::vec4 gold{0.98f, 0.83f, 0.45f, 1.0f};
    constexpr glm::vec4 warning{1.0f, 0.30f, 0.23f, 1.0f};
    glm::vec2 projectDirection(const glm::mat4& viewProjection, const glm::vec3& direction, glm::vec2 canvas)
    {
        const auto clip = viewProjection * glm::vec4{direction, 0};
        const float depth = std::max(std::abs(clip.w), 0.01f);
        glm::vec2 screen{clip.x / depth, clip.y / depth};
        const float edge = std::max(std::abs(screen.x), std::abs(screen.y));
        if (clip.w <= 0.0f && edge < 0.001f)
        {
            screen = {0.92f, 0.0f};
        }
        else if (clip.w <= 0.0f || edge > 0.92f)
        {
            screen *= 0.92f / edge;
        }
        return glm::vec2{screen.x + 1.0f, 1.0f - screen.y} * canvas * 0.5f;
    }

    std::optional<glm::vec2> projectLadderPoint(const glm::mat4& viewProjection, glm::vec2 canvas,
                                               float heading, float elevation)
    {
        const float horizontal = std::cos(elevation);
        const glm::vec3 direction{std::sin(heading) * horizontal, std::sin(elevation),
                                  -std::cos(heading) * horizontal};
        const auto clip = viewProjection * glm::vec4{direction, 0.0f};
        if (clip.w <= 0.01f)
        {
            return std::nullopt;
        }
        return glm::vec2{1.0f + clip.x / clip.w, 1.0f - clip.y / clip.w} * canvas * 0.5f;
    }

    int wrapHeading(int degrees)
    {
        return (degrees % 360 + 360) % 360;
    }
}

namespace
{
struct HudLayout
{
    UiCanvas& canvas;
    void rectangle(glm::vec2 p, glm::vec2 size, glm::vec4 color) { canvas.rectangle(p,size,color); }
    void line(glm::vec2 a, glm::vec2 b, float width, glm::vec4 color)
    {
        canvas.line(a,b,width+1.7f,shadow);
        canvas.line(a,b,width,color);
    }
    static auto circle(glm::vec2 center, float radius) { return UiCanvas::circlePoints(center,radius); }
    void outline(std::span<const glm::vec2> points, float width, glm::vec4 color)
    {
        canvas.outline(points,width+1.7f,shadow);
        canvas.outline(points,width,color);
    }
    void centeredText(glm::vec2 p, std::string_view value, float scale, glm::vec4 color)
    {
        p.x -= canvas.measureText(value,scale).x*0.5f;
        canvas.text(p+glm::vec2{1,1},value,scale,shadow);
        canvas.text(p,value,scale,color);
    }
    void rightText(glm::vec2 p, std::string_view value, float scale, glm::vec4 color)
    {
        p.x -= canvas.measureText(value,scale).x;
        canvas.text(p+glm::vec2{1,1},value,scale,shadow);
        canvas.text(p,value,scale,color);
    }
    void box(glm::vec2 center, glm::vec2 size, std::string_view value, float textScale)
    {
        const auto p = center - size * 0.5f;
        rectangle(p, size, glass);
        const std::array corners{p, p + glm::vec2{size.x, 0}, p + size, p + glm::vec2{0, size.y}};
        outline(corners, 1.35f, phosphor);
        const float fit = std::min(textScale, (size.x - 12.0f) / (6.0f * value.size()));
        centeredText(center - glm::vec2{0, 3.5f * fit}, value, fit, phosphor);
    }

    void headingTape(float centerX, float heading)
    {
        constexpr float pixelsPerDegree = 4.2f;
        constexpr float halfWidth = 152.0f;
        constexpr float baseline = 54.0f;
        line({centerX - halfWidth, baseline}, {centerX + halfWidth, baseline}, 1.25f, scaleColor);
        const int first = static_cast<int>(std::floor((heading - halfWidth / pixelsPerDegree) / 5.0f)) * 5;
        for (int tick = first; tick <= heading + halfWidth / pixelsPerDegree; tick += 5)
        {
            const float offset = (tick - heading) * pixelsPerDegree;
            if (std::abs(offset) > halfWidth) continue;
            const float x = centerX + offset;
            const bool major = tick % 10 == 0;
            line({x, baseline}, {x, baseline - (major ? 9.0f : 5.0f)}, 1.2f, scaleColor);
            if (!major || std::abs(offset) > halfWidth - 13.0f) continue;
            char number[8];
            std::snprintf(number, sizeof(number), "%03d", wrapHeading(tick));
            centeredText({x, baseline - 26.0f}, number, 1.6f, phosphor);
        }
        const std::array index{glm::vec2{centerX, baseline + 3}, glm::vec2{centerX - 5, baseline + 11},
                              glm::vec2{centerX + 5, baseline + 11}};
        outline(index, 1.3f, phosphor);
        char number[8];
        std::snprintf(number, sizeof(number), "%03d", wrapHeading(static_cast<int>(std::lround(heading))));
        box({centerX, baseline + 27.0f}, {54, 24}, number, 1.85f);
    }

    void pitchLadder(const glm::mat4& viewProjection, glm::vec2 canvas, float heading)
    {
        const float centerX = canvas.x * 0.5f;
        const float halfWidth = std::min(167.0f, canvas.x * 0.29f);
        for (int degrees = -85; degrees <= 85; degrees += 5)
        {
            const float elevation = glm::radians(static_cast<float>(degrees));
            for (float sign : {-1.0f, 1.0f})
            {
                const auto inner = projectLadderPoint(viewProjection, canvas, heading + sign * glm::radians(4.6f), elevation);
                const auto outer = projectLadderPoint(viewProjection, canvas,
                    heading + sign * glm::radians(degrees == 0 ? 15.5f : 10.5f), elevation);
                if (!inner || !outer || inner->y < 116.0f || inner->y > canvas.y - 134.0f ||
                    outer->y < 116.0f || outer->y > canvas.y - 134.0f ||
                    std::abs(outer->x - centerX) > halfWidth || std::abs(inner->x - centerX) > halfWidth)
                {
                    continue;
                }
                if (degrees < 0)
                {
                    for (int dash = 0; dash < 3; ++dash)
                    {
                        line(glm::mix(*inner, *outer, dash / 3.0f), glm::mix(*inner, *outer, (dash + 0.65f) / 3.0f),
                             1.15f, scaleColor);
                    }
                }
                else
                {
                    line(*inner, *outer, degrees == 0 ? 1.8f : 1.15f, degrees == 0 ? phosphor : scaleColor);
                }
                if (degrees != 0)
                {
                    const float hook = degrees > 0 ? 5.0f : -5.0f;
                    line(*inner, *inner + glm::vec2{0, hook}, 1.15f, scaleColor);
                }
                char number[8];
                std::snprintf(number, sizeof(number), "%d", degrees);
                centeredText(*outer + glm::vec2{sign * 21.0f, -4.3f}, number, 1.2f, scaleColor);
            }
        }
    }

    void bankScale(glm::vec2 center, float bank)
    {
        constexpr float radius = 72.0f;
        for (int degrees : {-60, -45, -30, -15, 0, 15, 30, 45, 60})
        {
            const float angle = glm::radians(static_cast<float>(degrees));
            const glm::vec2 tick{std::sin(angle), -std::cos(angle)};
            line(center + (radius - (degrees % 30 == 0 ? 8.0f : 4.0f)) * tick, center + radius * tick, 1.25f, scaleColor);
        }
        const float pointerAngle = std::clamp(bank, -glm::radians(60.0f), glm::radians(60.0f));
        const glm::vec2 index{std::sin(pointerAngle), -std::cos(pointerAngle)};
        const glm::vec2 across{-index.y, index.x};
        const auto point = center + (radius - 11.0f) * index;
        const auto base = point - 8.0f * index;
        const std::array pointer{point, base - 4.0f * across, base + 4.0f * across};
        outline(pointer, 1.4f, phosphor);
        char value[24];
        std::snprintf(value, sizeof(value), "BANK %+ld", std::lround(glm::degrees(bank)));
        centeredText(center - glm::vec2{0, 28}, value, 1.35f, phosphor);
    }
};

}

void FlightHud::build(UiCanvas& ui, const glm::mat4& viewProjection, int width, int height, const Aircraft& aircraft,
                      const glm::quat& orientation, float altitudeAgl, bool targetLocked,
                      std::optional<float> reloadProgress, std::optional<glm::vec2> airfieldOffset) const
{
    const float scale = std::min({width / 520.0f, height / 600.0f, 1.75f});
    const glm::vec2 canvas{width / scale, height / scale};
    ui.setSize(canvas);
    HudLayout hud{ui};
    const auto& integrity=aircraft.integrity;
    if (integrity.wingFraction(0)<0.999f || integrity.wingFraction(1)<0.999f || integrity.airframe<0.999f)
    {
        char damage[80];
        std::snprintf(damage,sizeof(damage),"WING L %.0f%%  R %.0f%%   ENGINE %.0f%%",
            integrity.wingFraction(0)*100,integrity.wingFraction(1)*100,integrity.engine*100);
        hud.centeredText({canvas.x*0.5f,canvas.y-76},damage,1.25f,gold);
    }
    if (aircraft.crashed)
    {
        hud.centeredText({canvas.x * 0.5f, 65.0f}, aircraft.obliterated ? "DESTROYED" : "CRASHED", 3.0f, warning);
        hud.centeredText({canvas.x * 0.5f, 98.0f}, "PRESS R TO RESTART", 1.55f, phosphor);
        return;
    }

    const auto& telemetry = aircraft.telemetry;
    const auto nose = orientation * glm::vec3{0, 0, -1};
    const auto right = orientation * glm::vec3{1, 0, 0};
    const auto up = orientation * glm::vec3{0, 1, 0};
    const float heading = std::atan2(nose.x, -nose.z);
    const float bank = std::atan2(-right.y, up.y);
    const float centerX = canvas.x * 0.5f;

    hud.headingTape(centerX, glm::degrees(heading));
    hud.pitchLadder(viewProjection, canvas, heading);
    hud.bankScale({centerX, canvas.y - 24.0f}, bank);

    const float spread = std::min(245.0f, canvas.x * 0.38f);
    const glm::vec2 speed{centerX - spread, canvas.y * 0.42f};
    const glm::vec2 altitude{centerX + spread, speed.y};
    char value[48];
    // Knots in the box, km/h below it.
    hud.centeredText(speed - glm::vec2{0, 34}, "KT", 1.45f, scaleColor);
    std::snprintf(value, sizeof(value), "%.0f", telemetry.airspeed * 1.943844f);
    hud.box(speed, {82, 32}, value, 2.7f);
    std::snprintf(value, sizeof(value), "%.0f KM/H", telemetry.airspeed * 3.6f);
    hud.centeredText(speed + glm::vec2{0, 29}, value, 1.45f, scaleColor);
    std::snprintf(value, sizeof(value), "THR %.0f%%", aircraft.throttle * 100.0f);
    hud.centeredText(speed + glm::vec2{0, 47}, value, 1.45f, phosphor);
    hud.line(speed + glm::vec2{-27, 64}, speed + glm::vec2{27, 64}, 1.0f, scaleColor);
    const float powerX = -27.0f + std::clamp(aircraft.enginePower, 0.0f, 1.0f) * 54.0f;
    hud.line(speed + glm::vec2{powerX, 60}, speed + glm::vec2{powerX, 68}, 2.0f, phosphor);
    std::snprintf(value, sizeof(value), "AOA %+.1f", glm::degrees(telemetry.angleOfAttack));
    hud.centeredText(speed + glm::vec2{0, 84}, value, 1.4f, scaleColor);
    std::snprintf(value, sizeof(value), "%+.1f G", telemetry.loadFactor);
    hud.centeredText(speed + glm::vec2{0, 102}, value, 1.4f, scaleColor);

    hud.centeredText(altitude - glm::vec2{0, 34}, "M AGL", 1.45f, scaleColor);
    std::snprintf(value, sizeof(value), "%.0f", altitudeAgl);
    hud.box(altitude, {90, 32}, value, 2.7f);
    std::snprintf(value, sizeof(value), "%+.1f M/S", telemetry.verticalSpeed);
    hud.centeredText(altitude + glm::vec2{0, 29}, value, 1.45f, phosphor);
    if (airfieldOffset && !aircraft.grounded)
    {
        const float range = glm::length(*airfieldOffset);
        const float bearing = glm::degrees(std::atan2(airfieldOffset->x, -airfieldOffset->y));
        const auto headingToField = (std::lround(bearing) + 360) % 360;
        std::snprintf(value, sizeof(value), "AIRFIELD %03ld  %.1f KM", headingToField, range / 1000.0f);
        hud.centeredText(altitude + glm::vec2{0, 48}, value, 1.25f, scaleColor);
    }
    if (aircraft.fuelLiters)
    {
        // Fuel lives on the right edge of the screen, outside the central flight symbology.
        const double fuel = *aircraft.fuelLiters;
        const bool leaking = aircraft.fuelLeakLitersPerSecond() > 0.0;
        const auto fuelColor = fuel < 1.0 || leaking ? warning : scaleColor;
        std::array<char, 48> lines[4];
        const char* fuelLabel = aircraft.burningTanks ? "FUEL FIRE %.1f L" : leaking ? "FUEL LEAK %.1f L" : "FUEL %.1f L";
        std::snprintf(lines[0].data(), lines[0].size(), fuel > 0.0 ? fuelLabel : "FUEL EMPTY", fuel);
        std::snprintf(lines[1].data(), lines[1].size(), "FUEL MASS %.1f KG", aircraft.fuelMass());
        std::snprintf(lines[2].data(), lines[2].size(), "TOTAL MASS %.1f KG", aircraft.currentMass);
        const auto endurance = aircraft.fuelEnduranceSeconds();
        if (!endurance)
            std::snprintf(lines[3].data(), lines[3].size(), "NO FUEL BURN");
        else if (const double rounded = std::ceil(*endurance); rounded >= 360000.0)
            std::snprintf(lines[3].data(), lines[3].size(), "TIME LEFT >99 H");
        else
        {
            const auto seconds = static_cast<int>(rounded);
            std::snprintf(lines[3].data(), lines[3].size(), "TIME LEFT %02d:%02d:%02d",
                          seconds / 3600, seconds / 60 % 60, seconds % 60);
        }
        constexpr float scales[4]{1.4f, 1.25f, 1.25f, 1.4f};
        const bool warn[4]{true, false, false, true};
        float widest = 0.0f;
        for (int i = 0; i < 4; ++i)
            widest = std::max(widest, ui.measureText(lines[i].data(), scales[i]).x);
        const float edge = canvas.x - 16.0f;
        // Sit in the top-right corner unless that would collide with the heading tape.
        const float top = edge - widest > centerX + 185.0f ? 18.0f : 78.0f;
        for (int i = 0; i < 4; ++i)
            hud.rightText({edge, top + i * 17.0f}, lines[i].data(), scales[i], warn[i] ? fuelColor : scaleColor);
    }
    if (aircraft.grounded)
        hud.centeredText({centerX, 103.0f}, aircraft.wheelBrake ? "BRAKING" : "GROUND  Q/E STEER  SPACE BRAKE", 1.45f, phosphor);
    if ((aircraft.failedGear & aircraft.installedGear) != 0)
        hud.centeredText({centerX, 127.0f}, "GEAR DAMAGED", 1.45f, warning);

    const auto aim = projectDirection(viewProjection, aircraft.pitchAimLocked ? nose : aircraft.aim, canvas);
    hud.outline(HudLayout::circle(aim, 15.5f), 1.35f, telemetry.stalled || targetLocked ? warning : gold);
    if (reloadProgress)
    {
        constexpr float halfWidth = 34.0f;
        const float center = std::clamp(aim.x, halfWidth + 4, canvas.x - halfWidth - 4);
        const float top = aim.y + 39 < canvas.y ? aim.y + 22 : aim.y - 39;
        hud.centeredText({center, top}, "RELOADING", 1.1f, gold);
        const glm::vec2 bar{center - halfWidth, top + 11};
        hud.rectangle(bar, {2 * halfWidth, 5}, shadow);
        if (*reloadProgress > 0)
            hud.rectangle(bar + glm::vec2{1,1}, {(2 * halfWidth - 2) * *reloadProgress, 3}, gold);
    }
    const auto forward = projectDirection(viewProjection, nose, canvas);
    hud.line(forward - glm::vec2{5, 0}, forward + glm::vec2{5, 0}, 1.4f, phosphor);
    hud.line(forward - glm::vec2{0, 5}, forward + glm::vec2{0, 5}, 1.4f, phosphor);
    const auto track = projectDirection(viewProjection, telemetry.track, canvas);
    if (telemetry.airspeed > 1.0f)
    {
        hud.outline(HudLayout::circle(track, 7.0f), 1.55f, phosphor);
        for (float sign : {-1.0f, 1.0f})
        {
            hud.line(track + glm::vec2{sign * 7.0f, 0}, track + glm::vec2{sign * 15.0f, 0}, 1.55f, phosphor);
        }
        hud.line(track - glm::vec2{0, 7}, track - glm::vec2{0, 13}, 1.55f, phosphor);
    }

    if (telemetry.stalled)
    {
        hud.centeredText({centerX, 103.0f}, "STALL", 2.05f, warning);
    }

}
