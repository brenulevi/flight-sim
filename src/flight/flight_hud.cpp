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
#include "rendering/vertex_buffer_layout.h"

namespace
{
    constexpr glm::vec4 phosphor{0.54f, 1.0f, 0.37f, 1.0f};
    constexpr glm::vec4 scaleColor{0.44f, 0.91f, 0.32f, 0.90f};
    constexpr glm::vec4 shadow{0.018f, 0.055f, 0.025f, 0.80f};
    constexpr glm::vec4 glass{0.016f, 0.065f, 0.027f, 0.46f};
    constexpr glm::vec4 gold{0.98f, 0.83f, 0.45f, 1.0f};
    constexpr glm::vec4 warning{1.0f, 0.30f, 0.23f, 1.0f};
    constexpr std::size_t circleSegments = 48;

    using Glyph = std::array<unsigned char, 7>;
    constexpr std::array<Glyph, 26> letters{{
        {14,17,17,31,17,17,17}, {30,17,17,30,17,17,30}, {14,17,16,16,16,17,14},
        {30,17,17,17,17,17,30}, {31,16,16,30,16,16,31}, {31,16,16,30,16,16,16},
        {14,17,16,23,17,17,15}, {17,17,17,31,17,17,17}, {14,4,4,4,4,4,14},
        {7,2,2,2,18,18,12}, {17,18,20,24,20,18,17}, {16,16,16,16,16,16,31},
        {17,27,21,21,17,17,17}, {17,25,21,19,17,17,17}, {14,17,17,17,17,17,14},
        {30,17,17,30,16,16,16}, {14,17,17,17,21,18,13}, {30,17,17,30,20,18,17},
        {15,16,16,14,1,1,30}, {31,4,4,4,4,4,4}, {17,17,17,17,17,17,14},
        {17,17,17,17,17,10,4}, {17,17,17,21,21,21,10}, {17,17,10,4,10,17,17},
        {17,17,10,4,4,4,4}, {31,1,2,4,8,16,31},
    }};
    constexpr std::array<Glyph, 10> digits{{
        {14,17,19,21,25,17,14}, {4,12,4,4,4,4,14}, {14,17,1,2,4,8,31},
        {30,1,1,14,1,1,30}, {2,6,10,18,31,2,2}, {31,16,16,30,1,1,30},
        {14,16,16,30,17,17,14}, {31,1,2,4,8,8,8}, {14,17,17,14,17,17,14},
        {14,17,17,15,1,1,14},
    }};

    Glyph glyph(char character)
    {
        if (character >= 'A' && character <= 'Z') return letters[character - 'A'];
        if (character >= '0' && character <= '9') return digits[character - '0'];
        switch (character)
        {
        case '+': return {0, 4, 4, 31, 4, 4, 0};
        case '-': return {0, 0, 0, 31, 0, 0, 0};
        case '.': return {0, 0, 0, 0, 0, 6, 6};
        case '/': return {1, 1, 2, 4, 8, 16, 16};
        case '%': return {24, 25, 2, 4, 8, 19, 3};
        default: return {};
        }
    }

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

struct FlightHud::Geometry
{
    std::vector<Vertex>& vertices;

    void triangle(glm::vec2 a, glm::vec2 b, glm::vec2 c, glm::vec4 color)
    {
        vertices.insert(vertices.end(), {{a, color}, {b, color}, {c, color}});
    }

    void quad(glm::vec2 a, glm::vec2 b, glm::vec2 c, glm::vec2 d, glm::vec4 color)
    {
        triangle(a, b, c, color);
        triangle(a, c, d, color);
    }

    void rectangle(glm::vec2 p, glm::vec2 size, glm::vec4 color)
    {
        quad(p, p + glm::vec2{size.x, 0}, p + size, p + glm::vec2{0, size.y}, color);
    }

    void stroke(glm::vec2 a, glm::vec2 b, float width, glm::vec4 color)
    {
        const auto delta = b - a;
        const float length = glm::length(delta);
        if (length > 0.001f)
        {
            const auto offset = glm::vec2{-delta.y, delta.x} * (0.5f * width / length);
            quad(a - offset, b - offset, b + offset, a + offset, color);
        }
    }

    void line(glm::vec2 a, glm::vec2 b, float width, glm::vec4 color)
    {
        stroke(a, b, width + 1.7f, shadow);
        stroke(a, b, width, color);
    }

    static std::array<glm::vec2, circleSegments> circle(glm::vec2 center, float radius)
    {
        std::array<glm::vec2, circleSegments> points;
        for (std::size_t i = 0; i < points.size(); ++i)
        {
            const float angle = glm::two_pi<float>() * static_cast<float>(i) / static_cast<float>(points.size());
            points[i] = center + radius * glm::vec2{std::cos(angle), std::sin(angle)};
        }
        return points;
    }

    void outline(std::span<const glm::vec2> points, float width, glm::vec4 color)
    {
        for (std::size_t i = 0; i < points.size(); ++i) stroke(points[i], points[(i + 1) % points.size()], width + 1.7f, shadow);
        for (std::size_t i = 0; i < points.size(); ++i) stroke(points[i], points[(i + 1) % points.size()], width, color);
    }

    void glyphs(glm::vec2 p, std::string_view value, float scale, glm::vec4 color)
    {
        for (char character : value)
        {
            const auto rows = glyph(character);
            for (int r = 0; r < 7; ++r)
            {
                int column = 0;
                while (column < 5)
                {
                    if (!(rows[r] & (16 >> column)))
                    {
                        ++column;
                        continue;
                    }
                    const int first = column++;
                    while (column < 5 && (rows[r] & (16 >> column))) ++column;
                    rectangle(p + glm::vec2{first * scale, r * scale}, {(column - first) * scale, scale}, color);
                }
            }
            p.x += 6.0f * scale;
        }
    }

    void text(glm::vec2 p, std::string_view value, float scale, glm::vec4 color)
    {
        glyphs(p + glm::vec2{1.0f, 1.0f}, value, scale, shadow);
        glyphs(p, value, scale, color);
    }

    void centeredText(glm::vec2 p, std::string_view value, float scale, glm::vec4 color)
    {
        p.x -= (6.0f * value.size() - 1.0f) * scale * 0.5f;
        text(p, value, scale, color);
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

FlightHud::FlightHud()
    : shader_(Shader::fromFiles(MINE_FLIGHT_SHADER_DIR "/flight_hud.vert", MINE_FLIGHT_SHADER_DIR "/flight_hud.frag")),
      buffer_(nullptr, 0, GL_STREAM_DRAW)
{
    const VertexBufferLayout layout(sizeof(Vertex), {
        {0, 2, GL_FLOAT, GL_FALSE, offsetof(Vertex, position)},
        {1, 4, GL_FLOAT, GL_FALSE, offsetof(Vertex, color)},
    });
    array_.addVertexBuffer(buffer_, layout);
    vertices_.reserve(10000);
}

void FlightHud::draw(const glm::mat4& viewProjection, int width, int height, const Aircraft& aircraft,
                     const glm::quat& orientation, float altitudeAgl)
{
    const float scale = std::min({width / 520.0f, height / 600.0f, 1.75f});
    const glm::vec2 canvas{width / scale, height / scale};
    vertices_.clear();
    Geometry hud{vertices_};
    if (aircraft.crashed)
    {
        hud.centeredText({canvas.x * 0.5f, 65.0f}, "CRASHED", 3.0f, warning);
        hud.centeredText({canvas.x * 0.5f, 98.0f}, "PRESS R TO RESTART", 1.55f, phosphor);
        drawVertices(canvas);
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
    hud.centeredText(speed - glm::vec2{0, 34}, "KM/H", 1.45f, scaleColor);
    std::snprintf(value, sizeof(value), "%.0f", telemetry.airspeed * 3.6f);
    hud.box(speed, {82, 32}, value, 2.7f);
    std::snprintf(value, sizeof(value), "THR %.0f%%", aircraft.throttle * 100.0f);
    hud.centeredText(speed + glm::vec2{0, 29}, value, 1.45f, phosphor);
    hud.line(speed + glm::vec2{-27, 46}, speed + glm::vec2{27, 46}, 1.0f, scaleColor);
    const float powerX = -27.0f + std::clamp(aircraft.enginePower, 0.0f, 1.0f) * 54.0f;
    hud.line(speed + glm::vec2{powerX, 42}, speed + glm::vec2{powerX, 50}, 2.0f, phosphor);
    std::snprintf(value, sizeof(value), "AOA %+.1f", glm::degrees(telemetry.angleOfAttack));
    hud.centeredText(speed + glm::vec2{0, 66}, value, 1.4f, scaleColor);
    std::snprintf(value, sizeof(value), "%+.1f G", telemetry.loadFactor);
    hud.centeredText(speed + glm::vec2{0, 84}, value, 1.4f, scaleColor);

    hud.centeredText(altitude - glm::vec2{0, 34}, "M AGL", 1.45f, scaleColor);
    std::snprintf(value, sizeof(value), "%.0f", altitudeAgl);
    hud.box(altitude, {90, 32}, value, 2.7f);
    std::snprintf(value, sizeof(value), "%+.1f M/S", telemetry.verticalSpeed);
    hud.centeredText(altitude + glm::vec2{0, 29}, value, 1.45f, phosphor);

    const auto aim = projectDirection(viewProjection, aircraft.steeringDirection(orientation), canvas);
    hud.outline(Geometry::circle(aim, 15.5f), 1.35f, telemetry.stalled ? warning : gold);
    const auto forward = projectDirection(viewProjection, nose, canvas);
    hud.line(forward - glm::vec2{5, 0}, forward + glm::vec2{5, 0}, 1.4f, phosphor);
    hud.line(forward - glm::vec2{0, 5}, forward + glm::vec2{0, 5}, 1.4f, phosphor);
    const auto track = projectDirection(viewProjection, telemetry.track, canvas);
    if (telemetry.airspeed > 1.0f)
    {
        hud.outline(Geometry::circle(track, 7.0f), 1.55f, phosphor);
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

    drawVertices(canvas);
}

void FlightHud::drawVertices(glm::vec2 canvas)
{
    glDisable(GL_DEPTH_TEST);
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    shader_.use();
    shader_.setVec3("canvasSize", {canvas.x, canvas.y, 0.0f});
    array_.bind();
    buffer_.bind();
    glBufferData(GL_ARRAY_BUFFER, static_cast<GLsizeiptr>(vertices_.size() * sizeof(Vertex)), vertices_.data(), GL_STREAM_DRAW);
    glDrawArrays(GL_TRIANGLES, 0, static_cast<GLsizei>(vertices_.size()));
    glDisable(GL_BLEND);
    glEnable(GL_DEPTH_TEST);
}
