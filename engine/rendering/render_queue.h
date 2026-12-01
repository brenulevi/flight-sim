#pragma once

#include <optional>
#include <vector>

#include <glm/mat4x4.hpp>
#include <glm/vec3.hpp>

class Mesh;
class Material;

struct RenderBounds
{
    glm::vec3 minimum;
    glm::vec3 maximum;
    bool operator==(const RenderBounds&) const = default;
};

struct WireframeStyle
{
    float gridSize = 0.0f;
    glm::vec3 color{1.0f};
    glm::vec3 gridColor{1.0f};
};

struct RenderItem
{
    const Mesh& mesh;
    const Material& material;
    glm::mat4 model{1.0f};
    bool castsShadow = true;
    // Bounds are in world space. Omitting them disables frustum culling.
    std::optional<RenderBounds> bounds;
    std::optional<WireframeStyle> wireframe;
};

using RenderQueue = std::vector<RenderItem>;
