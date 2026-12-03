#pragma once

#include <span>
#include <vector>
#include <string_view>
#include <glm/vec4.hpp>
#include "bitmap_font.h"
#include "rendering/orthographic_camera.h"
#include "ui_controls.h"

struct UiVertex { glm::vec2 position; glm::vec4 color; };

// CPU-side geometry in top-left-origin logical units. One canvas is one UI layer.
class UiCanvas
{
public:
    UiCanvas();
    void clear(glm::vec2 size);
    void setSize(glm::vec2 size);
    glm::vec2 size() const { return size_; }
    const OrthographicCamera& camera() const { return camera_; }
    std::span<const UiVertex> vertices() const { return vertices_; }
    void triangle(glm::vec2 a, glm::vec2 b, glm::vec2 c, glm::vec4 color);
    void quad(glm::vec2 a, glm::vec2 b, glm::vec2 c, glm::vec2 d, glm::vec4 color);
    void rectangle(glm::vec2 position, glm::vec2 size, glm::vec4 color);
    void framedRectangle(UiRect bounds, glm::vec4 border, glm::vec4 fill, float width = 1);
    void line(glm::vec2 a, glm::vec2 b, float width, glm::vec4 color);
    void outline(std::span<const glm::vec2> points, float width, glm::vec4 color);
    void circle(glm::vec2 center, float radius, float width, glm::vec4 color, int segments = 48);
    static std::vector<glm::vec2> circlePoints(glm::vec2 center, float radius, int segments = 48);
    void text(glm::vec2 position, std::string_view text, float scale, glm::vec4 color);
    glm::vec2 measureText(std::string_view text, float scale = 1) const { return font_.measure(text,scale); }

private:
    glm::vec2 size_{1};
    OrthographicCamera camera_{0,1,1,0};
    BitmapFont font_;
    std::vector<UiVertex> vertices_;
};
