#include "airplane_mesh.h"
#include "landing_gear.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <span>
#include <vector>

#include <glm/geometric.hpp>
#include <glm/ext/matrix_transform.hpp>
#include <glm/gtc/constants.hpp>

#include "rendering/vertex_buffer_layout.h"
#include "rendering/colored_vertex.h"

namespace
{
    constexpr glm::vec3 ivory{0.94f, 0.88f, 0.71f};
    constexpr glm::vec3 red{0.92f, 0.20f, 0.12f};
    constexpr glm::vec3 blueGlass{0.21f, 0.48f, 0.61f};
    constexpr glm::vec3 charcoal{0.14f, 0.21f, 0.24f};
    constexpr float wingHinge = 0.21f;
    constexpr float tailHinge = 3.20f;
    constexpr float finHinge = 3.43f;

    struct Geometry : VoxelMesh
    {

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
    std::shared_ptr<const Mesh> upload(const Geometry& geometry)
    {
        const VertexBufferLayout layout(sizeof(ColoredVertex), {
            {0, 3, GL_FLOAT, GL_FALSE, offsetof(ColoredVertex, position)},
            {1, 3, GL_FLOAT, GL_FALSE, offsetof(ColoredVertex, normal)},
            {2, 3, GL_FLOAT, GL_FALSE, offsetof(ColoredVertex, color)},
        });
        return std::make_shared<Mesh>(std::as_bytes(std::span(geometry.vertices)), geometry.indices, layout);
    }
}

static Geometry makeAirframe()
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
    return geometry;
}

static Geometry makeWing(std::size_t index)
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
    return geometry;
}

static Geometry makeHorizontalSurface(float left, float right, float trailingLeft, float trailingRight,
                                  float chord, float thickness)
{
    Geometry geometry;
    const float y = -thickness * 0.5f;
    geometry.panel({{{left, y, 0.024f}, {right, y, 0.024f}, {trailingRight, y, chord},
                     {trailingLeft, y, chord}}}, {0, thickness, 0}, red);
    return geometry;
}

static Geometry makeRudder()
{
    Geometry geometry;
    geometry.panel({{{-0.095f, 0.19f, 0.027f}, {-0.095f, 0.19f, 0.37f},
                     {-0.095f, 1.42f, 0.24f}, {-0.095f, 1.47f, 0.027f}}}, {0.19f, 0, 0}, charcoal);
    return geometry;
}

AirplaneMesh::AirplaneMesh()
    : airframe_(upload(makeAirframe())),
      wings_{upload(makeWing(0)), upload(makeWing(1))},
      surfaces_{upload(makeHorizontalSurface(-4.32f, -2.025f, -4.29f, -2.025f, 0.37f, 0.19f)),
                upload(makeHorizontalSurface(2.025f, 4.32f, 2.025f, 4.29f, 0.37f, 0.19f)),
                upload(makeHorizontalSurface(-1.44f, 1.44f, -1.31f, 1.31f, 0.49f, 0.115f)), upload(makeRudder())}
{
}

std::shared_ptr<const Mesh> AirplaneMesh::airframe() const { return airframe_; }
std::shared_ptr<const Mesh> AirplaneMesh::wing(std::size_t index) const { return wings_.at(index); }
std::shared_ptr<const Mesh> AirplaneMesh::surface(std::size_t index) const { return surfaces_.at(index); }

static Geometry makeEngineHousing(EngineKind kind)
{
    Geometry geometry;
    constexpr glm::vec3 metal{0.53f, 0.58f, 0.61f};
    if (kind == EngineKind::jet)
    {
        const std::array duct{Section{-1.0f, 0.22f, 0.22f, 0, charcoal}, Section{-0.78f, 0.33f, 0.33f, 0, metal},
                              Section{-0.20f, 0.33f, 0.33f, 0, metal}, Section{0.0f, 0.23f, 0.23f, 0, charcoal}};
        fuselage(geometry, duct);
    }
    else
    {
        const std::array casing{Section{-0.62f, 0.16f, 0.16f, 0, charcoal}, Section{-0.54f, 0.33f, 0.30f, 0, ivory},
                                Section{-0.43f, 0.37f, 0.33f, 0, ivory}, Section{-0.38f, 0.36f, 0.32f, 0, red},
                                Section{-0.11f, 0.31f, 0.29f, 0, metal}, Section{0, 0.24f, 0.23f, 0, charcoal}};
        fuselage(geometry, casing);
    }
    return geometry;
}

std::shared_ptr<const Mesh> AirplaneMesh::engine(EngineKind kind)
{
    auto geometry = makeEngineHousing(kind);
    if (kind == EngineKind::propeller)
    {
        const std::array spinner{Section{-0.90f, 0.025f, 0.025f, 0, ivory},
                                 Section{-0.75f, 0.155f, 0.155f, 0, red},
                                 Section{-0.61f, 0.125f, 0.125f, 0, charcoal}};
        fuselage(geometry, spinner);
        constexpr std::array blade{glm::vec3{0.08f, -0.075f, -0.74f}, glm::vec3{0.83f, -0.02f, -0.74f},
                                   glm::vec3{0.90f, 0.075f, -0.74f}, glm::vec3{0.08f, 0.095f, -0.74f}};
        geometry.panel(blade, {0, 0, 0.035f}, charcoal);
        auto opposite = blade;
        for (auto& point : opposite) point *= glm::vec3{-1, -1, 1};
        geometry.panel(opposite, {0, 0, 0.035f}, charcoal);
    }
    return upload(geometry);
}

const VoxelGrid& AirplaneMesh::engineHousingVoxels(EngineKind kind)
{
    static const auto propeller = VoxelGrid::voxelize(makeEngineHousing(EngineKind::propeller), 0.025f, {});
    static const auto jet = VoxelGrid::voxelize(makeEngineHousing(EngineKind::jet), 0.025f, {});
    return kind == EngineKind::jet ? jet : propeller;
}

Transform AirplaneMesh::engineTransform(glm::vec3 mount, const EngineMount& engine)
{
    const auto up = std::abs(engine.normal.y) > 0.9f ? glm::vec3{0, 0, 1} : glm::vec3{0, 1, 0};
    return {mount + engine.normal * (voxelSize * 0.5f), engine.rotation * glm::quatLookAtRH(engine.normal, up)};
}

std::shared_ptr<const Mesh> AirplaneMesh::landingGear(float strut)
{
    Geometry geometry;
    const float strutHeight = std::max(0.0f, strut - 0.05f);
    geometry.panel({{{0.06f, 0.0f, -0.08f}, {-0.06f, 0.0f, -0.08f},
                     {-0.06f, strutHeight, -0.08f}, {0.06f, strutHeight, -0.08f}}},
                   {0, 0, 0.16f}, {0.44f, 0.46f, 0.48f});
    constexpr int sides = 12;
    constexpr glm::vec3 rubber{0.07f, 0.075f, 0.08f};
    constexpr glm::vec3 metal{0.48f, 0.50f, 0.51f};
    constexpr float radius = LandingGear::tireRadius;
    constexpr float width = LandingGear::tireHalfWidth;
    const auto point = [](float side, float r, int i) {
        const float angle = glm::two_pi<float>() * i / sides;
        return glm::vec3{side, r * std::cos(angle), r * std::sin(angle)};
    };
    for (int i = 0; i < sides; ++i)
    {
        const auto left = point(-width, radius, i);
        const auto nextLeft = point(-width, radius, i + 1);
        const auto right = point(width, radius, i);
        const auto nextRight = point(width, radius, i + 1);
        geometry.face(std::array{left, nextLeft, nextRight, right}, rubber);
        geometry.face(std::array{glm::vec3{-width, 0, 0}, nextLeft, left}, rubber);
        geometry.face(std::array{glm::vec3{width, 0, 0}, right, nextRight}, rubber);
        geometry.face(std::array{glm::vec3{-0.112f, 0, 0}, point(-0.112f, 0.13f, i + 1), point(-0.112f, 0.13f, i)}, metal);
        geometry.face(std::array{glm::vec3{0.112f, 0, 0}, point(0.112f, 0.13f, i), point(0.112f, 0.13f, i + 1)}, metal);
    }
    return upload(geometry);
}

std::array<VoxelGrid, 7> AirplaneMesh::voxelParts()
{
    std::array<Geometry, 7> geometry{makeAirframe(), makeWing(0), makeWing(1),
        makeHorizontalSurface(-4.32f,-2.025f,-4.29f,-2.025f,0.37f,0.19f),
        makeHorizontalSurface(2.025f,4.32f,2.025f,4.29f,0.37f,0.19f),
        makeHorizontalSurface(-1.44f,1.44f,-1.31f,1.31f,0.49f,0.115f), makeRudder()};
    std::array<VoxelGrid, 7> result;
    for (std::size_t i=0; i<result.size(); ++i)
    {
        for (auto& v : geometry[i].vertices) v.position += partOrigins[i];
        result[i] = VoxelGrid::voxelize(geometry[i], voxelSize, palette);
    }
    return result;
}

const std::array<glm::vec3, 256>& AirplaneMesh::voxelColors()
{
    static const auto colors = [] {
        std::array<glm::vec3, 256> result{};
        for (std::size_t i = 1; i < result.size(); ++i)
        {
            const auto paint = voxelColor(static_cast<std::uint8_t>(i));
            result[i] = paintColors[std::clamp<std::size_t>(paint, 1, paintColorCount)];
        }
        return result;
    }();
    return colors;
}

std::shared_ptr<const Mesh> AirplaneMesh::uploadVoxels(const VoxelGrid& grid, glm::vec3 offset)
{
    return uploadVoxels(grid, offset, voxelColors());
}

std::shared_ptr<const Mesh> AirplaneMesh::uploadVoxels(const VoxelGrid& grid, glm::vec3 offset,
                                                       std::span<const glm::vec3> colors)
{
    const auto geometry = grid.mesh(colors, offset);
    const VertexBufferLayout layout(sizeof(ColoredVertex), {
        {0,3,GL_FLOAT,GL_FALSE,offsetof(ColoredVertex,position)},
        {1,3,GL_FLOAT,GL_FALSE,offsetof(ColoredVertex,normal)},
        {2,3,GL_FLOAT,GL_FALSE,offsetof(ColoredVertex,color)},
    });
    return std::make_shared<Mesh>(std::as_bytes(std::span(geometry.vertices)),geometry.indices,layout);
}
