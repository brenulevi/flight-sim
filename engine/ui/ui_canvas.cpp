#include "ui_canvas.h"

#include <cmath>
#include <stdexcept>
#include <numbers>
#include <glm/geometric.hpp>

UiCanvas::UiCanvas() { vertices_.reserve(10000); }
void UiCanvas::clear(glm::vec2 size) { setSize(size); vertices_.clear(); }
void UiCanvas::setSize(glm::vec2 size)
{
    if (!std::isfinite(size.x) || !std::isfinite(size.y) || size.x <= 0 || size.y <= 0)
        throw std::invalid_argument("UI canvas size must be positive");
    camera_.setBounds(0,size.x,size.y,0);
    size_ = size;
}
void UiCanvas::triangle(glm::vec2 a, glm::vec2 b, glm::vec2 c, glm::vec4 color)
{
    vertices_.insert(vertices_.end(),{{a,color},{b,color},{c,color}});
}
void UiCanvas::quad(glm::vec2 a, glm::vec2 b, glm::vec2 c, glm::vec2 d, glm::vec4 color)
{
    triangle(a,b,c,color); triangle(a,c,d,color);
}
void UiCanvas::rectangle(glm::vec2 p, glm::vec2 size, glm::vec4 color)
{
    quad(p,p+glm::vec2{size.x,0},p+size,p+glm::vec2{0,size.y},color);
}
void UiCanvas::framedRectangle(UiRect bounds, glm::vec4 border, glm::vec4 fill, float width)
{
    if (!std::isfinite(width) || width < 0) throw std::invalid_argument("UI border width must be nonnegative");
    const glm::vec2 inset{width};
    if (width > 0) rectangle(bounds.position, bounds.size, border);
    if (glm::all(glm::greaterThan(bounds.size, 2.0f * inset)))
        rectangle(bounds.position + inset, bounds.size - 2.0f * inset, fill);
}
void UiCanvas::line(glm::vec2 a, glm::vec2 b, float width, glm::vec4 color)
{
    if (!std::isfinite(width) || width <= 0) throw std::invalid_argument("UI stroke width must be positive");
    const auto delta = b-a;
    const float length = glm::length(delta);
    if (length <= 0.001f) return;
    const auto offset = glm::vec2{-delta.y,delta.x} * (0.5f*width/length);
    quad(a-offset,b-offset,b+offset,a+offset,color);
}
void UiCanvas::outline(std::span<const glm::vec2> points, float width, glm::vec4 color)
{
    if (points.size() < 2) return;
    for (std::size_t i=0;i<points.size();++i) line(points[i],points[(i+1)%points.size()],width,color);
}
std::vector<glm::vec2> UiCanvas::circlePoints(glm::vec2 center, float radius, int segments)
{
    if (segments < 3 || !std::isfinite(radius) || radius <= 0) throw std::invalid_argument("Invalid UI circle");
    std::vector<glm::vec2> points;
    points.reserve(segments);
    for (int i=0;i<segments;++i)
    {
        const float angle = 2*std::numbers::pi_v<float>*i/segments;
        points.push_back(center + radius*glm::vec2{std::cos(angle),std::sin(angle)});
    }
    return points;
}
void UiCanvas::circle(glm::vec2 center, float radius, float width, glm::vec4 color, int segments)
{
    outline(circlePoints(center,radius,segments),width,color);
}
void UiCanvas::text(glm::vec2 p, std::string_view value, float scale, glm::vec4 color)
{
    font_.measure(value,scale); // Validate text scale before appending geometry.
    const float origin = p.x;
    for (char character : value)
    {
        if (character == '\n') { p.x = origin; p.y += 8*scale; continue; }
        const auto rows = font_.glyph(character);
        for (int r=0;r<7;++r)
        {
            int column = 0;
            while (column < 5)
            {
                if (!(rows[r] & (16 >> column))) { ++column; continue; }
                const int first = column++;
                while (column < 5 && (rows[r] & (16 >> column))) ++column;
                rectangle(p+glm::vec2{first*scale,r*scale},{(column-first)*scale,scale},color);
            }
        }
        p.x += 6*scale;
    }
}
