#include "world_assets.h"
#include <algorithm>
#include <array>
#include <cstddef>
#include <span>
#include <glm/geometric.hpp>
#include "rendering/colored_vertex.h"
#include "rendering/material.h"
#include "rendering/mesh.h"
#include "rendering/shader.h"
#include "rendering/vertex_buffer_layout.h"
#include "terrain/airfield.h"

std::shared_ptr<const Mesh> createPhysicsCube(float cubeHalfSize)
{
    constexpr std::array normals{glm::vec3{1, 0, 0}, glm::vec3{-1, 0, 0}, glm::vec3{0, 1, 0},
                                 glm::vec3{0, -1, 0}, glm::vec3{0, 0, 1}, glm::vec3{0, 0, -1}};
    constexpr glm::vec3 color{0.99f, 0.42f, 0.10f};
    std::array<ColoredVertex, 24> vertices;
    std::array<unsigned int, 36> indices;
    for (unsigned int face = 0; face < normals.size(); ++face)
    {
        const auto& normal = normals[face];
        const auto axis = normal.y == 0.0f ? glm::vec3{0, 1, 0} : glm::vec3{1, 0, 0};
        const auto right = glm::cross(axis, normal);
        const auto up = glm::cross(normal, right);
        const unsigned int first = face * 4;
        vertices[first] = {(normal - right - up) * cubeHalfSize, normal, color};
        vertices[first + 1] = {(normal + right - up) * cubeHalfSize, normal, color};
        vertices[first + 2] = {(normal + right + up) * cubeHalfSize, normal, color};
        vertices[first + 3] = {(normal - right + up) * cubeHalfSize, normal, color};
        const std::array faceIndices{first, first + 1, first + 2, first, first + 2, first + 3};
        std::ranges::copy(faceIndices, indices.begin() + face * 6);
    }
    const VertexBufferLayout layout(sizeof(ColoredVertex), {
        {0, 3, GL_FLOAT, GL_FALSE, offsetof(ColoredVertex, position)},
        {1, 3, GL_FLOAT, GL_FALSE, offsetof(ColoredVertex, normal)},
        {2, 3, GL_FLOAT, GL_FALSE, offsetof(ColoredVertex, color)},
    });
    return std::make_shared<Mesh>(std::as_bytes(std::span(vertices)), indices, layout);
}

std::shared_ptr<Material> createVertexColorMaterial()
{
    auto shader = std::make_shared<Shader>(Shader::fromFiles(MINE_FLIGHT_SHADER_DIR "/vertex_color.vert",
                                                          MINE_FLIGHT_SHADER_DIR "/vertex_color.frag",
                                                          ENGINE_SHADER_DIR "/atmosphere.glsl"));
    return std::make_shared<Material>(std::move(shader));
}

std::shared_ptr<Material> createTerrainMaterial(bool withAirfield)
{
    auto material = createVertexColorMaterial();
    if (!withAirfield) return material;
    auto& shader = material->shader();
    shader.use();
    shader.setVec3("runwayBounds", {Airfield::centerX, Airfield::northEnd, Airfield::southEnd});
    shader.setFloat("runwayHalfWidth", Airfield::halfWidth);
    shader.setFloat("runwayElevation", Airfield::elevation);
    return material;
}
