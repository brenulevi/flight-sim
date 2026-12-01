#pragma once

#include <array>

#include <glm/mat4x4.hpp>

#include "rendering/mesh.h"

class Renderer;
class Shader;
struct ControlSurfaces;

class AirplaneMesh
{
public:
    AirplaneMesh();
    const Mesh& airframe() const;
    const Mesh& wing(std::size_t index) const;
    static constexpr std::array wingCenters{glm::vec3{-2.5f, -0.125f, -0.26f},
                                            glm::vec3{2.5f, -0.125f, -0.26f}};
    void drawWingSurface(const Renderer& renderer, Shader& shader, const glm::mat4& model,
                         std::size_t index, float aileron) const;
    void drawSurfaces(const Renderer& renderer, Shader& shader, const glm::mat4& model,
                      const ControlSurfaces& controls, bool wingsAttached = true) const;

private:
    Mesh airframe_;
    std::array<Mesh, 2> wings_;
    std::array<Mesh, 4> surfaces_;
};
