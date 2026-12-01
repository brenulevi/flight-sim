#include "airplane_mesh.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <span>
#include <vector>

#include <glm/geometric.hpp>
#include <glm/ext/matrix_transform.hpp>
#include <glm/gtc/constants.hpp>

#include "rendering/vertex_buffer_layout.h"
#include "rendering/renderer.h"
#include "rendering/shader.h"
#include "flight_model.h"
#include "world/terrain.h"

namespace
{
    constexpr glm::vec3 ivory{0.94f, 0.88f, 0.71f};
    constexpr glm::vec3 red{0.92f, 0.20f, 0.12f};
    constexpr glm::vec3 blueGlass{0.21f, 0.48f, 0.61f};
    constexpr glm::vec3 charcoal{0.14f, 0.21f, 0.24f};
    constexpr float wingHinge = 0.21f;
    constexpr float tailHinge = 3.20f;
    constexpr float finHinge = 3.43f;

    struct Geometry
    {
        std::vector<TerrainVertex> vertices;
        std::vector<unsigned int> indices;

        void face(std::span<const glm::vec3> corners, glm::vec3 color)
        {
            const auto normal = glm::normalize(glm::cross(corners[1] - corners[0], corners[2] - corners[0]));
            const auto first = static_cast<unsigned int>(vertices.size());
            for (const auto& corner : corners)
            {
                vertices.push_back({corner, normal, color});
            }
            for (unsigned int i = 1; i + 1 < corners.size(); ++i)
            {
                indices.insert(indices.end(), {first, first + i, first + i + 1});
            }
        }

        void panel(const std::array<glm::vec3, 4>& corners, glm::vec3 offset, glm::vec3 color)
        {
            face(corners, color);
            face(std::array{corners[3] + offset, corners[2] + offset, corners[1] + offset, corners[0] + offset}, color);
            for (std::size_t i = 0; i < corners.size(); ++i)
            {
                const auto a = corners[i];
                const auto b = corners[(i + 1) % corners.size()];
                face(std::array{b, a, a + offset, b + offset}, color);
            }
        }
    };

    struct Section
    {
        float z;
        float width;
        float height;
        float centerY;
        glm::vec3 color;
    };

    void fuselage(Geometry& geometry, std::span<const Section> sections)
    {
        constexpr int sides = 8;
        const auto corner = [](const Section& section, int index) {
            const float angle = (static_cast<float>(index) + 0.5f) * glm::two_pi<float>() / sides;
            return glm::vec3{section.width * std::cos(angle), section.centerY + section.height * std::sin(angle),
                             section.z};
        };
        for (int side = 0; side < sides; ++side)
        {
            const auto& nose = sections.front();
            const auto& tail = sections.back();
            geometry.face(std::array{glm::vec3{0, nose.centerY, nose.z}, corner(nose, side + 1), corner(nose, side)},
                          nose.color);
            geometry.face(std::array{glm::vec3{0, tail.centerY, tail.z}, corner(tail, side), corner(tail, side + 1)},
                          tail.color);
            for (std::size_t i = 0; i + 1 < sections.size(); ++i)
            {
                const auto& a = sections[i];
                const auto& b = sections[i + 1];
                geometry.face(std::array{corner(a, side), corner(a, side + 1), corner(b, side + 1), corner(b, side)},
                              a.color);
            }
        }
    }
    Mesh upload(const Geometry& geometry)
    {
        const VertexBufferLayout layout(sizeof(TerrainVertex), {
            {0, 3, GL_FLOAT, GL_FALSE, offsetof(TerrainVertex, position)},
            {1, 3, GL_FLOAT, GL_FALSE, offsetof(TerrainVertex, normal)},
            {2, 3, GL_FLOAT, GL_FALSE, offsetof(TerrainVertex, color)},
        });
        return Mesh(std::as_bytes(std::span(geometry.vertices)), geometry.indices, layout);
    }
}

static Mesh makeAirframe()
{
    Geometry geometry;
    const std::array body{Section{-3.92f, 0.20f, 0.20f, 0, charcoal}, Section{-3.66f, 0.57f, 0.48f, 0, red},
                          Section{-2.33f, 0.63f, 0.59f, 0, ivory}, Section{0.47f, 0.59f, 0.60f, 0, ivory},
                          Section{2.78f, 0.28f, 0.33f, 0.05f, ivory}, Section{3.88f, 0.16f, 0.19f, 0.10f, red}};
    fuselage(geometry, body);
    const std::array canopy{Section{-1.62f, 0.34f, 0.13f, 0.43f, blueGlass},
                            Section{-0.94f, 0.47f, 0.35f, 0.61f, blueGlass},
                            Section{0.35f, 0.40f, 0.29f, 0.58f, blueGlass},
                            Section{0.86f, 0.30f, 0.12f, 0.43f, blueGlass}};
    fuselage(geometry, canopy);

    geometry.panel({{{-1.65f, 0.08f, 2.72f}, {1.65f, 0.08f, 2.72f},
                     {1.47f, 0.08f, tailHinge}, {-1.47f, 0.08f, tailHinge}}}, {0, 0.14f, 0}, ivory);
    geometry.panel({{{-0.10f, 0.17f, 2.18f}, {-0.10f, 0.17f, finHinge},
                     {-0.10f, 1.49f, finHinge}, {-0.10f, 1.54f, 3.20f}}}, {0.20f, 0, 0}, red);
    return upload(geometry);
}

static Mesh makeWing(std::size_t index)
{
    Geometry geometry;
    constexpr float root = 0.55f;
    const auto panel = [&](std::array<glm::vec3, 4> corners, const glm::vec3& color) {
        for (auto& corner : corners)
        {
            corner.x *= index == 0 ? -1.0f : 1.0f;
            corner -= AirplaneMesh::wingCenters[index];
        }
        if (index == 0)
        {
            std::reverse(corners.begin(), corners.end());
        }
        geometry.panel(corners, {0, 0.23f, 0}, color);
    };
    panel({{{root, -0.24f, -0.42f}, {4.45f, -0.24f, -0.42f},
            {4.34f, -0.24f, wingHinge}, {root, -0.24f, wingHinge}}}, ivory);
    panel({{{root, -0.24f, wingHinge}, {2.0f, -0.24f, wingHinge},
            {2.0f, -0.24f, 0.58f}, {root, -0.24f, 0.58f}}}, ivory);
    panel({{{root, -0.24f, -0.42f}, {root, -0.24f, -1.20f},
            {0.9f, -0.24f, -1.20f}, {4.45f, -0.24f, -0.42f}}}, red);
    return upload(geometry);
}

static Mesh makeHorizontalSurface(float left, float right, float trailingLeft, float trailingRight,
                                  float chord, float thickness)
{
    Geometry geometry;
    const float y = -thickness * 0.5f;
    geometry.panel({{{left, y, 0.024f}, {right, y, 0.024f}, {trailingRight, y, chord},
                     {trailingLeft, y, chord}}}, {0, thickness, 0}, red);
    return upload(geometry);
}

static Mesh makeRudder()
{
    Geometry geometry;
    geometry.panel({{{-0.095f, 0.19f, 0.027f}, {-0.095f, 0.19f, 0.37f},
                     {-0.095f, 1.42f, 0.24f}, {-0.095f, 1.47f, 0.027f}}}, {0.19f, 0, 0}, charcoal);
    return upload(geometry);
}

AirplaneMesh::AirplaneMesh()
    : airframe_(makeAirframe()),
      wings_{makeWing(0), makeWing(1)},
      surfaces_{makeHorizontalSurface(-4.32f, -2.025f, -4.29f, -2.025f, 0.37f, 0.19f),
                makeHorizontalSurface(2.025f, 4.32f, 2.025f, 4.29f, 0.37f, 0.19f),
                makeHorizontalSurface(-1.44f, 1.44f, -1.31f, 1.31f, 0.49f, 0.115f), makeRudder()}
{
}

const Mesh& AirplaneMesh::airframe() const
{
    return airframe_;
}

const Mesh& AirplaneMesh::wing(std::size_t index) const
{
    return wings_[index];
}

void AirplaneMesh::drawWingSurface(const Renderer& renderer, Shader& shader, const glm::mat4& model,
                                   std::size_t index, float aileron) const
{
    const auto hinge = glm::vec3{0, -0.125f, wingHinge} - wingCenters[index];
    const float angle = index == 0 ? aileron : -aileron;
    shader.setMat4("model", glm::rotate(glm::translate(model, hinge), angle, glm::vec3{1, 0, 0}));
    renderer.draw(surfaces_[index]);
}

void AirplaneMesh::drawSurfaces(const Renderer& renderer, Shader& shader, const glm::mat4& model,
                                const ControlSurfaces& controls, bool wingsAttached) const
{
    if (wingsAttached)
    {
        for (std::size_t i = 0; i < wings_.size(); ++i)
        {
            const auto wingModel = glm::translate(model, wingCenters[i]);
            shader.setMat4("model", wingModel);
            renderer.draw(wings_[i]);
            drawWingSurface(renderer, shader, wingModel, i, controls.aileron);
        }
    }
    shader.setMat4("model", glm::rotate(glm::translate(model, glm::vec3{0, 0.15f, tailHinge}),
                                        -controls.elevator, glm::vec3{1, 0, 0}));
    renderer.draw(surfaces_[2]);
    shader.setMat4("model", glm::rotate(glm::translate(model, glm::vec3{0, 0, finHinge}),
                                        controls.rudder, glm::vec3{0, 1, 0}));
    renderer.draw(surfaces_[3]);
}
