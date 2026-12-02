#include "aircraft_editor_scene.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <glm/ext/matrix_transform.hpp>

#include "flight/airplane_mesh.h"
#include "flight/aircraft_structure.h"
#include "flight/landing_gear.h"
#include "platform/input.h"
#include "rendering/material.h"
#include "rendering/vertex_buffer_layout.h"
#include "scene/scene_manager.h"
#include "scene_ids.h"
#include "ui/ui_canvas.h"
#include "world/world_assets.h"

namespace
{
    constexpr glm::vec2 workshopSize{800, 600};
    constexpr glm::vec2 planOrigin{400, 324};
    constexpr float pixelsPerMeter = 34.0f;
    constexpr float initialAzimuth = glm::radians(35.0f);
    constexpr float initialElevation = glm::radians(30.0f);
    constexpr float initialDistance = 14.0f;
    constexpr glm::vec4 panel{0.040f, 0.075f, 0.098f, 1};
    constexpr glm::vec4 ink{0.88f, 0.95f, 0.96f, 1};
    constexpr glm::vec4 muted{0.58f, 0.73f, 0.76f, 1};
    constexpr glm::vec4 accent{0.48f, 0.92f, 0.91f, 1};
    constexpr glm::vec4 gridInk{0.11f, 0.19f, 0.23f, 1};
    constexpr glm::vec4 fixedInk{0.31f, 0.43f, 0.48f, 1};
    constexpr auto blueprintFile = "aircraft.wings";

    glm::vec2 plan(glm::vec3 position)
    {
        return planOrigin + glm::vec2{position.x, position.z} * pixelsPerMeter;
    }

    struct Bounds
    {
        glm::vec2 position, size;

        bool contains(glm::vec2 point) const
        {
            return glm::all(glm::greaterThanEqual(point, position)) && glm::all(glm::lessThan(point, position + size));
        }

        Bounds shifted(glm::vec2 offset) const { return {position + offset, size}; }
    };

    constexpr float viewportTop = 133.0f;
    constexpr float footerHeight = 68.0f;
    constexpr float paletteWidth = 172.0f;

    struct Layout
    {
        float scale;
        glm::vec2 size;

        glm::vec2 extra() const { return size - workshopSize; }
        float viewportBottom() const { return size.y - footerHeight; }
        Bounds right(Bounds bounds) const { return bounds.shifted({extra().x, 0}); }
        Bounds bottomRight(Bounds bounds) const { return bounds.shifted(extra()); }
        Bounds center(Bounds bounds) const { return bounds.shifted(extra() * 0.5f); }
    };

    Layout layout(glm::vec2 size)
    {
        const glm::vec2 ratios = size / workshopSize;
        const auto scale = std::min(ratios.x, ratios.y);
        return {scale, size / scale};
    }

    constexpr Bounds newButton{{365, 21}, {142, 29}};
    constexpr Bounds seedButton{{318, 273}, {164, 36}};
    constexpr Bounds loadButton{{451, 550}, {96, 30}};
    constexpr Bounds saveButton{{557, 550}, {96, 30}};
    constexpr Bounds flyButton{{663, 550}, {113, 30}};

    constexpr std::array<std::string_view, 8> partLabels{
        "AUTO", "BODY", "L WING", "R WING", "L ROLL", "R ROLL", "PITCH", "YAW"};
    constexpr std::array<std::size_t, AircraftLayout::partCount> mirrorParts{0, 2, 1, 4, 3, 5, 6};

    Bounds partButton(std::size_t index, const Layout& placement)
    {
        const float step = (placement.size.x - 48.0f) / partLabels.size();
        return {{24 + step * index, 99}, {step - 8, 26}};
    }

    enum class Icon { plan, physics, controls, place, erase, paint, box, seat, engine, wheel, hinge, mirror };

    constexpr Bounds paletteCell(int column, int y, int width, int height = 34)
    {
        return {{workshopSize.x - paletteWidth + 10 + column * (width + 4), y}, {width, height}};
    }

    constexpr auto viewButton = paletteCell(0, 158, 48, 39);
    constexpr auto physicsButton = paletteCell(1, 158, 48, 39);
    constexpr auto previewButton = paletteCell(2, 158, 48, 39);
    constexpr auto mirrorButton = paletteCell(0, 459, 152);
    constexpr Bounds swatchButton(int index) { return paletteCell(index - 1, 420, 35, 30); }
    constexpr Bounds inspector{{24, 146}, {232, 344}};
    constexpr Bounds previewSetting(std::size_t row, bool increase)
    {
        return {{increase ? 220.0f : 188.0f, 219.0f + 23.0f * row}, {26, 19}};
    }

    glm::vec3 reflected(glm::vec3 point)
    {
        return {-point.x, point.y, point.z};
    }

    glm::vec3 rayEnd(const PerspectiveCamera& camera, glm::vec2 size, glm::vec2 cursor)
    {
        const auto normalized = glm::vec2{2, -2} * cursor / size + glm::vec2{-1, 1};
        const auto inverse = glm::inverse(camera.projection(size.x / size.y) * camera.view());
        const auto farPoint = inverse * glm::vec4{normalized, 1, 1};
        return glm::vec3(farPoint) / farPoint.w;
    }

    void drawIcon(UiCanvas& canvas, Icon icon, glm::vec2 at, glm::vec4 color)
    {
        const auto line = [&](glm::vec2 a, glm::vec2 b) { canvas.line(at + a, at + b, 1.4f, color); };
        const auto rect = [&](glm::vec2 a, glm::vec2 b) {
            line(a, {b.x, a.y});
            line({b.x, a.y}, b);
            line(b, {a.x, b.y});
            line({a.x, b.y}, a);
        };
        const auto circle = [&](glm::vec2 p, float radius) { canvas.circle(at + p, radius, 1.4f, color, 12); };
        switch (icon)
        {
        case Icon::plan:
            rect({1, 1}, {13, 13});
            line({7, 1}, {7, 13});
            line({1, 7}, {13, 7});
            break;
        case Icon::physics:
            line({2, 12}, {12, 2}); line({7, 2}, {12, 2}); line({12, 2}, {12, 7});
            line({2, 12}, {13, 12});
            break;
        case Icon::controls:
            line({1, 3}, {13, 3}); line({1, 10}, {13, 10});
            line({5, 1}, {5, 5}); line({9, 8}, {9, 12});
            break;
        case Icon::place:
            rect({1, 1}, {13, 13});
            line({4, 7}, {10, 7}); line({7, 4}, {7, 10});
            break;
        case Icon::erase:
            line({1, 9}, {8, 2}); line({8, 2}, {13, 7}); line({13, 7}, {7, 13});
            line({7, 13}, {4, 13}); line({4, 13}, {1, 9}); line({4, 6}, {10, 10});
            break;
        case Icon::paint:
            rect({2, 1}, {12, 6});
            line({12, 3.5f}, {14, 3.5f}); line({14, 3.5f}, {14, 8}); line({14, 8}, {7, 8});
            line({7, 8}, {7, 13});
            break;
        case Icon::box:
            for (const float x : {1.0f, 13.0f})
                for (const float y : {1.0f, 13.0f})
                {
                    line({x, y}, {x + (x < 7 ? 4 : -4), y});
                    line({x, y}, {x, y + (y < 7 ? 4 : -4)});
                }
            break;
        case Icon::seat:
            circle({5, 2.5f}, 1.6f);
            line({3, 5}, {4, 11}); line({4, 11}, {12, 11}); line({7, 6}, {8, 8}); line({8, 8}, {12, 8});
            break;
        case Icon::engine:
            circle({7, 7}, 2.2f);
            line({1, 2}, {13, 12}); line({13, 2}, {1, 12});
            break;
        case Icon::wheel:
            circle({7, 8}, 5); circle({7, 8}, 1.4f); line({7, 1}, {7, 3});
            break;
        case Icon::hinge:
            circle({7, 7}, 2);
            line({1, 4}, {4, 6}); line({1, 10}, {4, 8}); line({10, 6}, {13, 4}); line({10, 8}, {13, 10});
            break;
        case Icon::mirror:
            line({7, 1}, {7, 13}); line({5, 3}, {1, 10}); line({1, 10}, {5, 10});
            line({9, 3}, {13, 10}); line({13, 10}, {9, 10});
            break;
        }
    }

    std::shared_ptr<const Mesh> buildPlatformGrid()
    {
        constexpr float height = -1.75f;
        constexpr float extent = 8.0f;
        constexpr glm::vec3 normal{0, 1, 0};
        std::vector<ColoredVertex> vertices;
        std::vector<unsigned int> indices;
        const auto strip = [&](float x0, float z0, float x1, float z1, glm::vec3 color) {
            const auto first = static_cast<unsigned int>(vertices.size());
            vertices.insert(vertices.end(), {{{x0, height, z0}, normal, color}, {{x0, height, z1}, normal, color},
                                             {{x1, height, z1}, normal, color}, {{x1, height, z0}, normal, color}});
            indices.insert(indices.end(), {first, first + 1, first + 2, first, first + 2, first + 3});
        };
        for (int line = -8; line <= 8; ++line)
        {
            const auto center = static_cast<float>(line);
            const float width = line == 0 ? 0.018f : 0.008f;
            const glm::vec3 color = line == 0 ? glm::vec3{0.18f, 0.42f, 0.44f} : glm::vec3{0.10f, 0.19f, 0.23f};
            strip(center - width, -extent, center + width, extent, color);
            strip(-extent, center - width, extent, center + width, color);
        }
        const VertexBufferLayout layout(sizeof(ColoredVertex), {
            {0, 3, GL_FLOAT, GL_FALSE, offsetof(ColoredVertex, position)},
            {1, 3, GL_FLOAT, GL_FALSE, offsetof(ColoredVertex, normal)},
            {2, 3, GL_FLOAT, GL_FALSE, offsetof(ColoredVertex, color)}
        });
        return std::make_shared<Mesh>(std::as_bytes(std::span(vertices)), indices, layout);
    }
}

struct AircraftEditorScene::PaletteTool
{
    Tool tool;
    Bounds bounds;
    Icon icon;
    std::string_view label;
    int key;
    std::string_view shortcut;
};

const std::array<AircraftEditorScene::PaletteTool, 8> AircraftEditorScene::paletteTools_{{
    {Tool::voxels,    paletteCell(0, 221, 74), Icon::place,  "PLACE",  GLFW_KEY_V, "V"},
    {Tool::erase,     paletteCell(1, 221, 74), Icon::erase,  "ERASE",  GLFW_KEY_E, "E"},
    {Tool::paint,     paletteCell(0, 259, 74), Icon::paint,  "PAINT",  GLFW_KEY_C, "C"},
    {Tool::box,       paletteCell(1, 259, 74), Icon::box,    "ASSIGN", GLFW_KEY_B, "B"},
    {Tool::seat,      paletteCell(0, 320, 74), Icon::seat,   "SEAT",   GLFW_KEY_T, "T"},
    {Tool::engine,    paletteCell(1, 320, 74), Icon::engine, "ENGINE", GLFW_KEY_G, "G"},
    {Tool::wheel,     paletteCell(0, 358, 74), Icon::wheel,  "WHEEL",  GLFW_KEY_W, "W"},
    {Tool::hinge,     paletteCell(1, 358, 74), Icon::hinge,  "HINGE",  GLFW_KEY_H, "H"},
}};

struct AircraftEditorScene::PhysicsPreview
{
    explicit PhysicsPreview(const AircraftBlueprint& blueprint) : structure(&blueprint)
    {
        const auto colliders = structure.colliders();
        colliderCount = colliders.size();
        mass = structure.mass();
        for (const auto& box : colliders)
        {
            const auto extent = box.halfExtents * 2.0f;
            centerOfMass += box.center * (extent.x * extent.y * extent.z * box.density);
        }
        if (mass > 0) centerOfMass /= mass;

        auto attached = structure;
        for (const auto& fragment : attached.separate())
        {
            looseVoxels[fragment.part] += fragment.voxels.count();
            looseCenters.push_back(fragment.voxels.centroid());
        }
        structure.updateAircraft(aircraft);
        aircraft.aerodynamicReferenceCenter = centerOfMass;
    }

    AircraftStructure structure;
    Aircraft aircraft;
    float mass = 0;
    glm::vec3 centerOfMass{0};
    std::size_t colliderCount = 0;
    std::array<std::size_t, AircraftLayout::partCount> looseVoxels{};
    std::vector<glm::vec3> looseCenters;
};

AircraftEditorScene::AircraftEditorScene(std::shared_ptr<AircraftBlueprint> blueprint)
    : Scene(glm::radians(45.0f), 0.03f, 100.0f), blueprint_(std::move(blueprint)),
      platformGrid_(buildPlatformGrid()), material_(createVertexColorMaterial()),
      fixedMaterial_(std::make_shared<Material>(*material_)),
      addMaterial_(std::make_shared<Material>(*material_)), eraseMaterial_(std::make_shared<Material>(*material_)),
      azimuth_(initialAzimuth), elevation_(initialElevation), distance_(initialDistance)
{
    environment_.sky.color = glm::vec3(panel);
    environment_.ambientLight = glm::vec3{0.59f, 0.64f, 0.68f};
    const auto lamp = entities_.create();
    entities_.emplace<Transform>(lamp, Transform{{0, 0, 0},
        glm::quatLookAtRH(glm::normalize(glm::vec3{-0.7f, -1.0f, 0.5f}), {0, 1, 0})});
    entities_.emplace<DirectionalLightComponent>(lamp, glm::vec3{0.40f, 0.40f, 0.36f}, 9.0f);

    fixedMaterial_->tint = {0.47f, 0.61f, 0.68f};
    addMaterial_->tint = {0.37f, 1.0f, 0.84f};
    eraseMaterial_->tint = {1.0f, 0.32f, 0.27f};
    const float block = AirplaneMesh::voxelSize;
    VoxelGrid marker(glm::vec3{-block / 2}, {1, 1, 1}, block);
    marker.set({0, 0, 0}, 1);
    previewMesh_ = AirplaneMesh::uploadVoxels(marker);

    for (std::size_t i = 0; i < partMeshes_.size(); ++i)
    {
        rebuildPart(i);
        const auto& grid = blueprint_->part(i);
        const int bottom = static_cast<int>(std::lround(grid.origin().y / grid.cellSize()));
        minLayer_ = std::min(minLayer_, bottom);
        maxLayer_ = std::max(maxLayer_, bottom + grid.size().y - 1);
    }
    rebuildWheels();
    rebuildEngine();
    updateCamera();
    addRenderSource([this](RenderQueue& queue) { submitWorkshop(queue); });
    addUiLayer([this](UiCanvas& canvas, const RenderView& view) { draw(canvas, view); });
}

void AircraftEditorScene::updateCamera()
{
    const float horizontal = distance_ * std::cos(elevation_);
    camera().lookAt(focus_ + glm::vec3{horizontal * std::sin(azimuth_), distance_ * std::sin(elevation_),
                                      -horizontal * std::cos(azimuth_)}, focus_);
}

AircraftEditorScene::~AircraftEditorScene() = default;

void AircraftEditorScene::rebuildPart(std::size_t part)
{
    const auto& grid = blueprint_->part(part);
    partMeshes_[part] = grid.count() ? AirplaneMesh::uploadVoxels(grid) : nullptr;
    auto& outline = planOutlines_[part];
    outline.clear();
    const auto size = grid.size();
    for (int z = 0; z < size.z; ++z)
        for (int x = 0; x < size.x; ++x)
            for (int y = 0; y < size.y; ++y)
                if (grid.get({x, y, z}))
                {
                    outline.push_back(plan(grid.center({x, y, z})));
                    break;
                }
}

void AircraftEditorScene::rebuildWheels()
{
    for (std::size_t i = 0; i < wheelMeshes_.size(); ++i)
        wheelMeshes_[i] = AirplaneMesh::landingGear(i, bool(blueprint_->layout().gear[i]));
}

void AircraftEditorScene::rebuildEngine()
{
    const auto& design = blueprint_->layout();
    engineToolKind_ = design.engineKind;
    engineMesh_ = design.engine ? AirplaneMesh::engine(design.engineKind) : nullptr;
}

void AircraftEditorScene::refreshPhysicsPreview()
{
    physicsPreview_ = std::make_unique<PhysicsPreview>(*blueprint_);
}

std::optional<AircraftEditorScene::Face> AircraftEditorScene::pickFace(glm::vec2 windowSize, glm::vec2 cursor) const
{
    const auto end = rayEnd(camera(), windowSize, cursor);

    std::optional<Face> nearest;
    float fraction = 2.0f;
    for (std::size_t part = 0; part < partMeshes_.size(); ++part)
    {
        if (const auto hit = blueprint_->part(part).trace(camera().position(), end); hit && hit->fraction < fraction)
        {
            fraction = hit->fraction;
            nearest = Face{{part, hit->cell}, hit->normal};
        }
    }
    return nearest;
}

std::optional<std::size_t> AircraftEditorScene::pickWheel(glm::vec2 windowSize, glm::vec2 cursor) const
{
    const auto origin = camera().position();
    const auto direction = glm::normalize(rayEnd(camera(), windowSize, cursor) - origin);
    constexpr float radiusSquared = LandingGear::tireRadius * LandingGear::tireRadius;
    float nearest = hovered_ ? glm::length(blueprint_->mountPoint(hovered_->anchor) - origin) : 100.0f;
    std::optional<std::size_t> wheel;
    for (std::size_t i = 0; i < wheelMeshes_.size(); ++i)
    {
        const auto hub = blueprint_->wheelHub(i);
        if (!hub) continue;
        const auto offset = *hub - origin;
        const auto along = glm::dot(offset, direction);
        const float radialSquared = glm::dot(offset, offset) - along * along;
        if (along <= 0 || radialSquared > radiusSquared) continue;
        const float entry = along - std::sqrt(radiusSquared - radialSquared);
        if (entry >= nearest) continue;
        nearest = entry;
        wheel = i;
    }
    return wheel;
}

std::array<std::optional<AircraftAttachment>, 2>
AircraftEditorScene::voxelTargets(const Face& face, bool erase) const
{
    const auto& source = blueprint_->part(face.anchor.part);
    const auto location = source.center(face.anchor.cell) + (erase ? glm::vec3{0} : face.normal * source.cellSize());
    const auto index = erase ? face.anchor.part : activePart_.value_or(face.anchor.part);
    const auto at = [&](std::size_t part, glm::vec3 point) -> std::optional<AircraftAttachment> {
        const auto cell = blueprint_->cellAt(part, point);
        if (erase == bool(blueprint_->part(part).get(cell)) &&
            blueprint_->canSetPartVoxel(part, cell, erase ? 0 : materialIndex_))
            return AircraftAttachment{part, cell};
        return std::nullopt;
    };
    const auto selected = at(index, location);
    if (!selected) return {};
    return {selected, mirror_ ? at(mirrorParts[index], reflected(location)) : std::nullopt};
}

void AircraftEditorScene::assignModule(const Face& face)
{
    bool changed = false;
    switch (tool_)
    {
    case Tool::voxels:
    case Tool::erase:
    case Tool::paint:
    case Tool::wheel:
    case Tool::box: return;
    case Tool::seat:
        changed = blueprint_->setSeat(face.anchor);
        message_ = changed ? "PILOT SEAT ATTACHED" : "SELECT A BODY VOXEL FOR THE SEAT";
        break;
    case Tool::engine:
        changed = blueprint_->setEngine(face.anchor, face.normal);
        if (changed)
        {
            blueprint_->setEngineKind(engineToolKind_);
            rebuildEngine();
        }
        message_ = changed ? "ENGINE MOUNTED   I TO CHECK THRUST" : "SELECT A BODY OR WING FACE";
        break;
    case Tool::hinge:
        if (activePart_ && *activePart_ >= 3 &&
            face.anchor.part == AircraftLayout::controlParents[*activePart_ - 3])
        {
            if (!hingeStart_)
            {
                hingeStart_ = face.anchor;
                message_ = "SELECT THE SECOND POINT ON THE PARENT";
                return;
            }
            changed = blueprint_->setHinge(*activePart_ - 3, {*hingeStart_, face.anchor});
        }
        message_ = changed ? "HINGE SET   P PREVIEW   R REVERSE" : "PICK TWO DIFFERENT POINTS ON THE PARENT";
        break;
    }
    if (changed)
    {
        tool_ = Tool::voxels;
        hingeStart_.reset();
    }
}

void AircraftEditorScene::useWheelTool(glm::vec2 windowSize, glm::vec2 cursor, bool clicked)
{
    hoveredWheel_ = pickWheel(windowSize, cursor);
    if (!hoveredWheel_ && hovered_)
    {
        const auto& mounts = blueprint_->layout().gear;
        for (std::size_t i = 0; i < mounts.size(); ++i)
            if (mounts[i] && mounts[i]->part == hovered_->anchor.part && mounts[i]->cell == hovered_->anchor.cell)
            {
                hoveredWheel_ = i;
                break;
            }
    }
    if (!clicked) return;
    if (hoveredWheel_)
    {
        selectedWheel_ = hoveredWheel_;
        const bool steering = blueprint_->layout().steerableGear & (1u << *selectedWheel_);
        message_ = steering ? "STEERING ON   S TO TOGGLE   CLICK A MOUNT TO MOVE" :
                              "STEERING OFF   S TO TOGGLE   CLICK A MOUNT TO MOVE";
        return;
    }
    if (!hovered_) return;
    if (!selectedWheel_)
    {
        for (std::size_t i = 0; i < wheelMeshes_.size(); ++i)
            if (!blueprint_->wheelHub(i))
            {
                selectedWheel_ = i;
                break;
            }
        if (!selectedWheel_)
        {
            message_ = "CLICK A WHEEL TO SELECT AND MOVE IT";
            return;
        }
    }
    if (blueprint_->setGear(*selectedWheel_, hovered_->anchor))
    {
        rebuildWheels();
        selectedWheel_.reset();
        message_ = "WHEEL MOUNTED   CLICK THE WHEEL TO SELECT IT";
    }
    else message_ = "SELECT A BODY OR WING VOXEL";
}

void AircraftEditorScene::selectTool(Tool tool)
{
    previewStructure_.reset();
    hingeStart_.reset();
    boxStart_.reset();
    selectedWheel_.reset();
    hoveredWheel_.reset();
    painting_ = false;
    const auto previous = tool_;
    tool_ = tool;
    switch (tool_)
    {
    case Tool::voxels: message_.clear(); break;
    case Tool::erase: message_ = "CLICK A VOXEL TO ERASE"; break;
    case Tool::paint: message_ = "PICK A COLOR   CLICK OR DRAG TO PAINT"; break;
    case Tool::box:
        if (!activePart_ || previous == Tool::box)
        {
            tool_ = Tool::voxels;
            message_ = activePart_ ? "BOX ASSIGN CANCELED" : "SELECT A DESTINATION PART FIRST";
        }
        else message_ = "CLICK TWO CORNER VOXELS TO ASSIGN THE BOX";
        break;
    case Tool::seat: message_ = "CLICK A BODY VOXEL TO ANCHOR THE SEAT"; break;
    case Tool::engine: message_ = "CLICK A FACE   J PROP OR JET   R FLIP MOUNTED THRUST"; break;
    case Tool::hinge:
        if (activePart_ && *activePart_ >= 3) message_ = "CLICK TWO POINTS ALONG THE PARENT EDGE";
        else
        {
            tool_ = Tool::voxels;
            message_ = "SELECT A ROLL, PITCH OR YAW PART FIRST";
        }
        break;
    case Tool::wheel: message_ = "CLICK A MOUNT TO PLACE OR A WHEEL TO SELECT"; break;
    }
}

void AircraftEditorScene::paintVoxel(AircraftAttachment anchor)
{
    bool changed = blueprint_->setPartVoxel(anchor.part, anchor.cell, materialIndex_);
    if (mirror_)
    {
        const auto counterpart = mirrorParts[anchor.part];
        const auto cell = blueprint_->cellAt(counterpart, reflected(blueprint_->mountPoint(anchor)));
        if (blueprint_->part(counterpart).get(cell) && blueprint_->setPartVoxel(counterpart, cell, materialIndex_))
        {
            if (counterpart == anchor.part) changed = true;
            else rebuildPart(counterpart);
        }
    }
    if (changed) rebuildPart(anchor.part);
}

void AircraftEditorScene::submitWorkshop(RenderQueue& queue) const
{
    if (showPlan_) return;
    if (camera().position().y > -1.75f) queue.push_back({*platformGrid_, *material_, glm::mat4{1}, false});
    for (std::size_t part = 0; part < partMeshes_.size(); ++part)
    {
        if (!partMeshes_[part]) continue;
        glm::mat4 transform{1};
        if (previewStructure_ && part >= 3)
        {
            const auto pivot = previewStructure_->pivots()[part];
            const auto rotation = previewStructure_->controlRotation(part, {previewAngle_, previewAngle_, previewAngle_});
            transform = glm::translate(glm::mat4{1}, pivot) * glm::mat4_cast(rotation) *
                        glm::translate(glm::mat4{1}, -pivot);
        }
        const bool dim = activePart_ && *activePart_ != part;
        queue.push_back({*partMeshes_[part], dim ? *fixedMaterial_ : *material_, transform, false});
    }

    const auto& design = blueprint_->layout();
    if (engineMesh_ && design.engine && blueprint_->part(design.engine->part).get(design.engine->cell))
    {
        const auto pose = AirplaneMesh::engineTransform(blueprint_->mountPoint(*design.engine), design.engineMountNormal);
        queue.push_back({*engineMesh_, *material_,
                         glm::translate(glm::mat4{1}, pose.position) * glm::mat4_cast(pose.rotation), false});
    }
    for (std::size_t i = 0; i < wheelMeshes_.size(); ++i)
    {
        const auto hub = blueprint_->wheelHub(i);
        if (!hub) continue;
        const auto& material = selectedWheel_ == i || hoveredWheel_ == i ? *addMaterial_ : *material_;
        queue.push_back({*wheelMeshes_[i], material, glm::translate(glm::mat4{1}, *hub), false});
    }

    const auto drawMarker = [&](glm::vec3 center, const Material& material, float scale) {
        const auto transform = glm::scale(glm::translate(glm::mat4{1}, center), glm::vec3{scale});
        queue.push_back({*previewMesh_, material, transform, false});
    };
    if (tool_ != Tool::voxels && tool_ != Tool::box && tool_ != Tool::erase)
    {
        if (hovered_ && !hoveredWheel_)
            drawMarker(blueprint_->mountPoint(hovered_->anchor) + hovered_->normal * 0.07f, *addMaterial_, 1.1f);
        if (hingeStart_) drawMarker(blueprint_->mountPoint(*hingeStart_), *addMaterial_, 1.3f);
    }
    if (boxStart_) drawMarker(blueprint_->mountPoint(*boxStart_), *addMaterial_, 1.35f);
    if (tool_ == Tool::box && hovered_) drawMarker(blueprint_->mountPoint(hovered_->anchor), *addMaterial_, 1.2f);
    const auto& previewMaterial = erasing_ ? *eraseMaterial_ : *addMaterial_;
    for (const auto& target : preview_)
        if (target) drawMarker(blueprint_->mountPoint(*target), previewMaterial, erasing_ ? 1.035f : 0.94f);

}

void AircraftEditorScene::update(const SceneUpdate& frame)
{
    if (frame.inputWidth <= 0 || frame.inputHeight <= 0) return;
    const auto& input = frame.input;
    const glm::vec2 windowSize{frame.inputWidth, frame.inputHeight};
    const auto placement = layout(windowSize);
    const auto cursor = glm::vec2(input.cursorPosition());
    const auto previousPointer = pointer_;
    pointer_ = cursor / placement.scale;
    const auto left = input.mouseButton(GLFW_MOUSE_BUTTON_LEFT);
    const auto right = input.mouseButton(GLFW_MOUSE_BUTTON_RIGHT);
    const auto middle = input.mouseButton(GLFW_MOUSE_BUTTON_MIDDLE);
    const auto pressed = [&](int key) { return input.key(key).pressed; };
    const auto clicked = [&](Bounds bounds) { return left.pressed && bounds.contains(pointer_); };
    const bool control = input.key(GLFW_KEY_LEFT_CONTROL).down || input.key(GLFW_KEY_RIGHT_CONTROL).down;
    if (!left.down) painting_ = false;
    if (left.pressed && placement.right(newButton).contains(pointer_))
    {
        if (confirmNew_)
        {
            *blueprint_ = AircraftBlueprint::blank();
            for (std::size_t part = 0; part < partMeshes_.size(); ++part) rebuildPart(part);
            rebuildWheels();
            rebuildEngine();
            activePart_.reset();
            hovered_.reset();
            preview_ = {};
            hingeStart_.reset();
            boxStart_.reset();
            previewStructure_.reset();
            physicsPreview_.reset();
            selectTool(Tool::voxels);
            showPlan_ = false;
            orbiting_ = false;
            confirmNew_ = false;
            message_ = "PLACE THE FIRST FRAME VOXEL TO BEGIN";
        }
        else
        {
            confirmNew_ = true;
            message_ = "CLICK CONFIRM NEW TO REPLACE THE CURRENT DESIGN";
        }
        return;
    }
    if (confirmNew_ && (left.pressed || pressed(GLFW_KEY_ESCAPE)))
    {
        confirmNew_ = false;
        message_.clear();
    }
    if (pressed(GLFW_KEY_F6))
    {
        frame.scenes.requestScene(flightSceneId);
        return;
    }

    if (pressed(GLFW_KEY_TAB) || clicked(placement.right(viewButton)))
    {
        showPlan_ = !showPlan_;
        selectTool(Tool::voxels);
        physicsPreview_.reset();
        orbiting_ = false;
    }
    if (pressed(GLFW_KEY_I) || clicked(placement.right(physicsButton)))
    {
        selectTool(Tool::voxels);
        if (physicsPreview_) physicsPreview_.reset();
        else refreshPhysicsPreview();
        showPlan_ = false;
        orbiting_ = false;
    }
    if (pressed(GLFW_KEY_P) || clicked(placement.right(previewButton)))
    {
        const bool open = !previewStructure_;
        selectTool(Tool::voxels);
        showPlan_ = false;
        physicsPreview_.reset();
        if (open)
        {
            previewStructure_ = std::make_unique<AircraftStructure>(blueprint_.get());
            message_ = "CONTROL PREVIEW   P TO RESUME BUILDING";
        }
        orbiting_ = false;
    }
    if (pressed(GLFW_KEY_ESCAPE))
    {
        showPlan_ = false;
        physicsPreview_.reset();
        selectTool(Tool::voxels);
    }
    if (!showPlan_ && !physicsPreview_ && !previewStructure_)
    {
        if (pressed(GLFW_KEY_M) || clicked(placement.right(mirrorButton))) mirror_ = !mirror_;
        for (int i = 1; i < static_cast<int>(AirplaneMesh::palette.size()); ++i)
            if (pressed(GLFW_KEY_0 + i) || clicked(placement.right(swatchButton(i))))
                materialIndex_ = static_cast<std::uint8_t>(i);
    }

    if ((left.pressed && placement.bottomRight(saveButton).contains(pointer_)) || (control && pressed(GLFW_KEY_S)))
    {
        try
        {
            blueprint_->save(blueprintFile);
            message_ = "SAVED AIRCRAFT.WINGS";
        }
        catch (const std::exception&) { message_ = "COULD NOT SAVE AIRCRAFT.WINGS"; }
    }
    if ((left.pressed && placement.bottomRight(loadButton).contains(pointer_)) || (control && pressed(GLFW_KEY_O)))
    {
        try
        {
            *blueprint_ = AircraftBlueprint::load(blueprintFile);
            for (std::size_t part = 0; part < partMeshes_.size(); ++part) rebuildPart(part);
            rebuildWheels();
            rebuildEngine();
            selectTool(Tool::voxels);
            if (physicsPreview_) refreshPhysicsPreview();
            message_ = "LOADED AIRCRAFT.WINGS";
        }
        catch (const std::exception&) { message_ = "AIRCRAFT.WINGS MISSING OR INVALID"; }
    }
    if ((left.pressed && placement.bottomRight(flyButton).contains(pointer_)) || pressed(GLFW_KEY_ENTER))
    {
        if (blueprint_->flightReady()) frame.scenes.requestScene(aircraftTestFlightSceneId);
        else message_ = "CONNECT THE WINGS, BODY AND CONTROL HINGES";
        return;
    }

    const bool inView = pointer_.x >= 0 && pointer_.x < placement.size.x - paletteWidth &&
                        pointer_.y >= viewportTop && pointer_.y < placement.viewportBottom() &&
                        (!physicsPreview_ || !inspector.contains(pointer_));
    const float scroll = inView ? static_cast<float>(input.scrollDelta().y) : 0.0f;
    preview_ = {};
    hovered_.reset();
    hoveredWheel_.reset();
    if (showPlan_)
    {
        const int layerStep = static_cast<int>(pressed(GLFW_KEY_RIGHT_BRACKET)) -
                              static_cast<int>(pressed(GLFW_KEY_LEFT_BRACKET)) + (scroll > 0) - (scroll < 0);
        layer_ = std::clamp(layer_ + layerStep, minLayer_, maxLayer_);
        return;
    }
    if (!physicsPreview_ && clicked(placement.center(seedButton)) &&
        std::ranges::none_of(partMeshes_, [](const auto& mesh) { return bool(mesh); }))
    {
        blueprint_->setPartVoxel(0, blueprint_->cellAt(0, glm::vec3{0}), materialIndex_);
        rebuildPart(0);
        activePart_.reset();
        selectTool(Tool::voxels);
        message_ = "GROW THE FRAME OR SELECT A WING ROLE";
        return;
    }

    if (left.pressed)
    {
        for (std::size_t i = 0; i < partLabels.size(); ++i)
            if (partButton(i, placement).contains(pointer_))
            {
                activePart_ = i ? std::optional{i - 1} : std::nullopt;
                selectTool(Tool::voxels);
                return;
            }
    }
    if (!physicsPreview_ && !previewStructure_)
    {
        for (const auto& item : paletteTools_)
            if ((!control && pressed(item.key)) || clicked(placement.right(item.bounds)))
            {
                selectTool(item.tool);
                break;
            }
    }
    if (!physicsPreview_ && tool_ == Tool::engine)
    {
        if (pressed(GLFW_KEY_J))
        {
            engineToolKind_ = engineToolKind_ == EngineKind::jet ? EngineKind::propeller : EngineKind::jet;
            message_ = engineToolKind_ == EngineKind::jet ? "JET SELECTED   CLICK A MOUNT FACE"
                                                         : "PROPELLER SELECTED   CLICK A MOUNT FACE";
        }
        if (pressed(GLFW_KEY_R) && blueprint_->reverseEngineThrust())
            message_ = "THRUST DIRECTION REVERSED   I TO CHECK";
    }
    if (physicsPreview_ && left.pressed)
    {
        const auto change = [&](std::size_t row, float& value, float step, float min, float max) {
            const auto up = previewSetting(row, true).contains(pointer_);
            const auto down = previewSetting(row, false).contains(pointer_);
            value = std::clamp(value + step * (up - down), min, max);
        };
        change(0, previewSpeedKmh_, 15.0f, 0.0f, 450.0f);
        change(1, previewAngleOfAttack_, 1.0f, -25.0f, 25.0f);
        change(2, previewThrottle_, 0.1f, 0.0f, 1.0f);
    }
    if (pressed(GLFW_KEY_S) && !control && tool_ == Tool::wheel)
    {
        if (selectedWheel_)
        {
            blueprint_->toggleGearSteering(*selectedWheel_);
            message_ = blueprint_->layout().steerableGear & (1u << *selectedWheel_) ?
                           "WHEEL STEERING ON" : "WHEEL STEERING OFF";
        }
        else message_ = "SELECT A WHEEL TO CHANGE STEERING";
    }
    if (!physicsPreview_ && tool_ != Tool::engine && pressed(GLFW_KEY_R) && activePart_ && *activePart_ >= 3 &&
        blueprint_->reverseHinge(*activePart_ - 3))
    {
        if (previewStructure_) previewStructure_ = std::make_unique<AircraftStructure>(blueprint_.get());
        message_ = "HINGE DIRECTION REVERSED";
    }
    previewAngle_ = 0.38f * std::sin(frame.elapsedSeconds * 4.0f);

    if (pressed(GLFW_KEY_HOME))
    {
        azimuth_ = initialAzimuth;
        elevation_ = initialElevation;
        distance_ = initialDistance;
        focus_ = glm::vec3{0};
    }
    if (middle.pressed && inView) orbiting_ = true;
    if (!middle.down) orbiting_ = false;
    const auto delta = pointer_ - previousPointer;
    if (orbiting_ && !middle.pressed)
    {
        if (input.key(GLFW_KEY_LEFT_SHIFT).down || input.key(GLFW_KEY_RIGHT_SHIFT).down)
        {
            const auto& view = camera().view();
            const glm::vec3 rightAxis{view[0][0], view[1][0], view[2][0]};
            const glm::vec3 upAxis{view[0][1], view[1][1], view[2][1]};
            focus_ += (-rightAxis * delta.x + upAxis * delta.y) * (distance_ * 0.0015f);
            focus_ = glm::clamp(focus_, glm::vec3{-6, -2, -6}, glm::vec3{6, 2, 6});
        }
        else
        {
            azimuth_ = std::remainder(azimuth_ - delta.x * 0.008f, glm::two_pi<float>());
            elevation_ = std::clamp(elevation_ + delta.y * 0.008f, -1.48f, 1.48f);
        }
    }
    distance_ = std::clamp(distance_ * std::exp(-scroll * 0.14f), 1.3f, 36.0f);
    updateCamera();
    if (!inView || orbiting_ || previewStructure_) return;
    hovered_ = pickFace(windowSize, cursor);
    if (physicsPreview_)
    {
        if (left.pressed) activePart_ = hovered_ ? std::optional{hovered_->anchor.part} : std::nullopt;
        return;
    }
    if (tool_ == Tool::wheel)
    {
        useWheelTool(windowSize, cursor, left.pressed);
        return;
    }
    if (!hovered_) return;
    if (tool_ == Tool::paint)
    {
        painting_ = painting_ || left.pressed;
        if (painting_) paintVoxel(hovered_->anchor);
        return;
    }
    if (tool_ == Tool::box)
    {
        if (!left.pressed) return;
        if (!boxStart_)
        {
            boxStart_ = hovered_->anchor;
            message_ = "CLICK THE OPPOSITE CORNER VOXEL";
            return;
        }
        if (blueprint_->assignBox(*boxStart_, hovered_->anchor, *activePart_))
        {
            for (std::size_t part = 0; part < partMeshes_.size(); ++part) rebuildPart(part);
            message_ = "BOX ASSIGNED TO SELECTED PART";
        }
        else message_ = "BOX EMPTY OR CELLS OUTSIDE DESTINATION ROLE";
        boxStart_.reset();
        tool_ = Tool::voxels;
        hovered_ = pickFace(windowSize, cursor);
        return;
    }
    if (tool_ != Tool::voxels && tool_ != Tool::erase)
    {
        if (left.pressed) assignModule(*hovered_);
        return;
    }

    const bool shift = input.key(GLFW_KEY_LEFT_SHIFT).down || input.key(GLFW_KEY_RIGHT_SHIFT).down;
    if (tool_ == Tool::voxels && shift && activePart_ && left.pressed)
    {
        const auto source = hovered_->anchor;
        const auto point = blueprint_->mountPoint(source);
        if (blueprint_->moveVoxel(source, *activePart_))
        {
            rebuildPart(source.part);
            rebuildPart(*activePart_);
            if (mirror_)
            {
                const auto reflectedPart = mirrorParts[source.part];
                const auto destination = mirrorParts[*activePart_];
                const AircraftAttachment reflectedSource{reflectedPart, blueprint_->cellAt(reflectedPart, reflected(point))};
                if (blueprint_->moveVoxel(reflectedSource, destination))
                {
                    rebuildPart(reflectedPart);
                    rebuildPart(destination);
                }
            }
            message_ = "VOXEL ASSIGNED TO SELECTED PART";
        }
        return;
    }

    const bool alt = input.key(GLFW_KEY_LEFT_ALT).down || input.key(GLFW_KEY_RIGHT_ALT).down;
    erasing_ = tool_ == Tool::erase || right.pressed || right.down || alt;
    preview_ = voxelTargets(*hovered_, erasing_);
    if (!left.pressed && !right.pressed) return;

    for (const auto& target : preview_)
    {
        if (!target) continue;
        if (blueprint_->setPartVoxel(target->part, target->cell, erasing_ ? 0 : materialIndex_))
        {
            rebuildPart(target->part);
            message_.clear();
        }
    }
    hovered_ = pickFace(windowSize, cursor);
    preview_ = hovered_ ? voxelTargets(*hovered_, erasing_) : decltype(preview_){};

}

void AircraftEditorScene::drawPlan(UiCanvas& canvas) const
{
    const auto size = canvas.size();
    const float width = size.x - paletteWidth;
    const float centerX = width * 0.5f;
    const auto offset = glm::vec2{width - workshopSize.x, size.y - workshopSize.y} * 0.5f;
    const float bottom = size.y - footerHeight;
    canvas.rectangle({0, viewportTop}, {width, bottom - viewportTop}, {0.055f, 0.10f, 0.13f, 1});
    canvas.line({centerX, viewportTop}, {centerX, bottom}, 1, gridInk);
    canvas.text({centerX + 12, viewportTop + 12}, "NOSE", 1.1f, muted);
    canvas.text({centerX + 12, bottom - 20}, "TAIL", 1.1f, muted);

    constexpr float block = AirplaneMesh::voxelSize * pixelsPerMeter;
    for (const auto& outline : planOutlines_)
        for (const auto center : outline)
            canvas.rectangle(offset + center - glm::vec2{block / 2}, glm::vec2{block}, fixedInk);

    for (std::size_t part = 0; part < partMeshes_.size(); ++part)
    {
        const auto& grid = blueprint_->part(part);
        const float height = (layer_ + 0.5f) * AirplaneMesh::voxelSize;
        const int y = blueprint_->cellAt(part, {0, height, 0}).y;
        const auto size = grid.size();
        if (y < 0 || y >= size.y) continue;
        for (int z = 0; z < size.z; ++z)
            for (int x = 0; x < size.x; ++x)
                if (const auto material = grid.get({x, y, z}))
                {
                    const auto center = plan(grid.center({x, y, z}));
                    canvas.rectangle(offset + center - glm::vec2{block / 2 - 0.25f}, glm::vec2{block - 0.5f},
                                     glm::vec4{AirplaneMesh::palette[material], 1});
                }
    }

}

void AircraftEditorScene::drawPhysics(UiCanvas& canvas, const RenderView& view) const
{
    const auto& preview = *physicsPreview_;
    auto aircraft = preview.aircraft;
    aircraft.enginePower = previewThrottle_;
    const float alpha = glm::radians(previewAngleOfAttack_);
    const BodyState body{Transform{}, glm::vec3{0, -std::sin(alpha), -std::cos(alpha)} * (previewSpeedKmh_ / 3.6f),
                         glm::vec3{0}, preview.centerOfMass};
    FlightForceSamples samples;
    calculateFlightForces(body, aircraft, 0.0f, &samples);

    constexpr glm::vec4 massColor{1.0f, 0.79f, 0.28f, 1.0f};
    constexpr glm::vec4 thrustColor{1.0f, 0.55f, 0.27f, 1.0f};
    constexpr glm::vec4 gearColor{0.62f, 0.72f, 1.0f, 1.0f};
    constexpr glm::vec4 hingeColor{0.86f, 0.64f, 1.0f, 1.0f};
    constexpr glm::vec4 looseColor{1.0f, 0.41f, 0.51f, 1.0f};
    const auto viewProjection = view.viewProjection();
    const auto project = [&](glm::vec3 point) -> std::optional<glm::vec2> {
        const auto clip = viewProjection * glm::vec4{point, 1.0f};
        if (clip.w <= 0.03f || std::abs(clip.z) > clip.w) return {};
        return canvas.size() * (glm::vec2{0.5f} + glm::vec2{0.5f, -0.5f} * glm::vec2(clip) / clip.w);
    };
    const auto line = [&](glm::vec3 a, glm::vec3 b, float width, glm::vec4 color) {
        const auto start = project(a), end = project(b);
        if (start && end && glm::distance(*start, *end) > 0.01f) canvas.line(*start, *end, width, color);
    };
    const auto marker = [&](glm::vec3 point, std::string_view label, glm::vec4 color, float radius) {
        if (const auto p = project(point))
        {
            canvas.circle(*p, radius, 1.6f, color, 16);
            if (!label.empty()) canvas.text(*p + glm::vec2{radius + 4, -4}, label, 1.05f, color);
        }
    };
    const auto arrow = [&](glm::vec3 point, glm::vec3 force, glm::vec4 color) {
        const float magnitude = glm::length(force);
        if (magnitude < 1.0f) return;
        const auto start = project(point), end = project(point + force * (std::min(magnitude / 1800.0f, 2.8f) / magnitude));
        if (!start || !end || glm::distance(*start, *end) < 2.0f) return;
        const auto axis = glm::normalize(*end - *start);
        const glm::vec2 perpendicular{-axis.y, axis.x};
        canvas.line(*start, *end, 1.7f, color);
        const auto base = *end - axis * std::min(7.0f, glm::distance(*start, *end));
        canvas.triangle(*end, base + perpendicular * 3.0f, base - perpendicular * 3.0f, color);
    };

    glm::vec3 liftCenter{0}, lift{0};
    float liftWeight = 0;
    for (const auto& sample : samples.wingLift)
    {
        const auto weight = glm::length(sample.force);
        lift += sample.force;
        liftCenter += sample.point * weight;
        liftWeight += weight;
        arrow(sample.point, sample.force, accent);
    }
    if (liftWeight > 1.0f) marker(liftCenter / liftWeight, "WING LIFT", accent, 7);
    if (glm::length(samples.thrust) > 1.0f)
    {
        arrow(samples.thrustPoint, samples.thrust, thrustColor);
        marker(samples.thrustPoint, "THRUST", thrustColor, 4);
    }
    if (preview.mass > 0) marker(preview.centerOfMass, "CM", massColor, 6);

    for (std::size_t i = 0; i < aircraft.gearHubs.size(); ++i)
    {
        if (aircraft.failedGear & (1u << i)) continue;
        const auto hub = aircraft.gearHubs[i];
        constexpr glm::vec3 up{0, 1, 0};
        const auto top = hub + up * LandingGear::probeStartAboveHub;
        const auto contact = hub - up * LandingGear::tireRadius;
        line(top, contact, 2, gearColor);
        marker(contact, {}, gearColor, 4);
        marker(contact + up * LandingGear::maxCompression, {}, gearColor, 2);
    }
    const auto& hinges = preview.structure.layout().hinges;
    for (std::size_t i = 0; i < hinges.size(); ++i)
    {
        const auto part = i + 3;
        if (activePart_ && *activePart_ != part) continue;
        if (!preview.structure.part(part).count()) continue;
        const auto pivot = preview.structure.pivots()[part];
        const auto axis = i == 3 ? glm::vec3{0, 0.45f, 0} : glm::vec3{0.45f, 0, 0};
        const auto first = hinges[i] ? preview.structure.mountPoint(hinges[i]->first) : pivot - axis;
        const auto last = hinges[i] ? preview.structure.mountPoint(hinges[i]->last) : pivot + axis;
        line(first, last, 2, hingeColor);
        marker(pivot, {}, hingeColor, 4);
    }
    for (const auto center : preview.looseCenters) marker(center, {}, looseColor, 5);

    canvas.rectangle(inspector.position, inspector.size, {0.04f, 0.075f, 0.098f, 0.97f});
    canvas.rectangle(inspector.position, {3, inspector.size.y}, accent);
    canvas.text({37, 158}, "AIRFRAME PHYSICS", 1.4f, ink);
    char info[96];
    const auto stat = [&](float y, glm::vec4 color, const char* format, auto... values) {
        std::snprintf(info, sizeof(info), format, values...);
        canvas.text({37, y}, info, 1.14f, color);
    };
    stat(181, massColor, "MASS %.0f KG / %.2f KN", preview.mass, preview.mass * 0.00981f);
    stat(198, massColor, "CM X%+.2f Y%+.2f Z%+.2f M", preview.centerOfMass.x, preview.centerOfMass.y, preview.centerOfMass.z);
    stat(224, ink, "AIRSPEED %.0f KM/H", previewSpeedKmh_);
    stat(247, ink, "ANGLE OF ATTACK %+.0f DEG", previewAngleOfAttack_);
    stat(270, ink, "THROTTLE %.0f%%", 100.0f * previewThrottle_);
    for (std::size_t row = 0; row < 3; ++row)
    {
        for (const bool increase : {false, true})
        {
            const auto bounds = previewSetting(row, increase);
            canvas.rectangle(bounds.position, bounds.size, bounds.contains(pointer_) ? gridInk : fixedInk);
            canvas.text(bounds.position + glm::vec2{10, 5}, increase ? "+" : "-", 1.1f, ink);
        }
    }
    const auto thrustMoment = glm::cross(samples.thrustPoint - preview.centerOfMass, samples.thrust);
    stat(297, thrustColor, "THRUST %.2f KN / %.2f KNM", glm::length(samples.thrust) / 1000, glm::length(thrustMoment) / 1000);
    stat(314, accent, "WING LIFT %.2f KN", glm::length(lift) / 1000);
    stat(331, gearColor, "GEAR RAY  %.2f M TRAVEL", LandingGear::maxCompression);
    stat(348, hingeColor, "HINGE AXIS");
    stat(365, muted, "%zu AIRFRAME COLLIDER BOXES", preview.colliderCount);
    std::size_t loose = 0;
    for (const auto count : preview.looseVoxels) loose += count;
    stat(382, loose ? looseColor : muted, "%zu DISCONNECTED VOXELS", loose);
    if (activePart_)
    {
        const auto part = *activePart_;
        const auto label = partLabels[part + 1];
        stat(410, ink, "%.*s", static_cast<int>(label.size()), label.data());
        stat(427, muted, "%.1f KG / %zu VOXELS", preview.structure.partMass(part), preview.structure.part(part).count());
        stat(444, preview.looseVoxels[part] ? looseColor : muted, "%zu LOOSE VOXELS", preview.looseVoxels[part]);
        if (hovered_ && hovered_->anchor.part == part)
            stat(461, muted, "CRUSH LOAD %.2f KN/CELL",
                 AircraftStructure::crushForce(part, blueprint_->mountPoint(hovered_->anchor)) / 1000);
    }
    else stat(410, muted, "SELECT A PART TO INSPECT");
}

void AircraftEditorScene::drawPalette(UiCanvas& canvas) const
{
    const auto size = canvas.size();
    const float x = size.x - paletteWidth;
    const float height = size.y - footerHeight - viewportTop;
    const glm::vec2 shift{size.x - workshopSize.x, 0};
    const bool building = !showPlan_ && !physicsPreview_ && !previewStructure_;
    constexpr glm::vec4 surface{0.062f, 0.105f, 0.13f, 1};
    constexpr glm::vec4 inactive{0.102f, 0.165f, 0.19f, 1};
    constexpr glm::vec4 selected{0.13f, 0.31f, 0.33f, 1};
    constexpr glm::vec4 disabled{0.32f, 0.42f, 0.46f, 1};
    canvas.rectangle({x, viewportTop}, {paletteWidth, height}, surface);
    canvas.rectangle({x, viewportTop}, {1, height}, fixedInk);

    const auto heading = [&](float y, std::string_view text) {
        canvas.text({x + 10, y}, text, 1.05f, muted);
    };
    const auto tile = [&](Bounds bounds, Icon icon, std::string_view label, std::string_view key,
                          bool active, bool enabled) {
        bounds = bounds.shifted(shift);
        const auto p = bounds.position;
        const bool hovered = enabled && bounds.contains(pointer_);
        canvas.rectangle(p, bounds.size, active ? selected : hovered ? gridInk : inactive);
        if (active) canvas.rectangle(p + glm::vec2{0, bounds.size.y - 2}, {bounds.size.x, 2}, accent);
        const auto color = active ? accent : enabled ? ink : disabled;
        drawIcon(canvas, icon, p + glm::vec2{7, 5}, color);
        const auto keySize = canvas.measureText(key, 0.95f);
        const glm::vec2 badge{p.x + bounds.size.x - keySize.x - 9, p.y + 6};
        canvas.rectangle(badge - glm::vec2{3, 2}, keySize + glm::vec2{6, 4}, surface);
        canvas.text(badge, key, 0.95f, enabled ? muted : disabled);
        canvas.text(p + glm::vec2{7, bounds.size.y - 13}, label, bounds.size.x < 50 ? 0.9f : 1.0f, color);
    };

    heading(143, "VIEW MODES");
    tile(viewButton, Icon::plan, "PLAN", "TAB", showPlan_, true);
    tile(physicsButton, Icon::physics, "PHYSICS", "I", bool(physicsPreview_), true);
    tile(previewButton, Icon::controls, "TEST", "P", bool(previewStructure_), true);
    heading(206, "BUILD TOOLS");
    heading(305, "MOUNTS");
    for (const auto& item : paletteTools_)
    {
        const auto label = item.tool == Tool::engine ?
                               (engineToolKind_ == EngineKind::jet ? "JET" : "PROPELLER") : item.label;
        tile(item.bounds, item.icon, label, item.shortcut, building && tool_ == item.tool, building);
    }

    heading(405, "COLORS");
    for (int i = 1; i < static_cast<int>(AirplaneMesh::palette.size()); ++i)
    {
        const auto bounds = swatchButton(i).shifted(shift);
        const auto p = bounds.position;
        const bool chosen = i == materialIndex_;
        canvas.rectangle(p, bounds.size, chosen ? accent : building && bounds.contains(pointer_) ? gridInk : inactive);
        canvas.rectangle(p + glm::vec2{2}, bounds.size - glm::vec2{4}, surface);
        canvas.rectangle(p + glm::vec2{5, 5}, {15, 20}, {AirplaneMesh::palette[i] * (building ? 1.0f : 0.48f), 1});
        const char number[] = {static_cast<char>('0' + i), '\0'};
        canvas.text(p + glm::vec2{24, 11}, number, 1.0f, building ? ink : disabled);
    }
    tile(mirrorButton, Icon::mirror, mirror_ ? "MIRROR ON" : "MIRROR", "M", mirror_ && building, building);
}

void AircraftEditorScene::draw(UiCanvas& canvas, const RenderView& view) const
{
    if (view.width <= 0 || view.height <= 0) return;
    const auto placement = layout({view.width, view.height});
    canvas.setSize(placement.size);
    if (physicsPreview_) drawPhysics(canvas, view);
    canvas.rectangle({0, 0}, {placement.size.x, viewportTop}, panel);
    canvas.rectangle({0, placement.viewportBottom()}, {placement.size.x, footerHeight}, panel);
    canvas.text({24, 19}, "AIRCRAFT WORKSHOP", 2.3f, ink);
    if (showPlan_) canvas.text({24, 53}, "SCROLL OR [ ] TO CHANGE LAYER", 1.2f, muted);
    if (physicsPreview_) canvas.text({24, 53}, "CLICK A PART TO INSPECT", 1.2f, muted);
    if (showPlan_ || physicsPreview_ || previewStructure_)
        canvas.text({24, 75}, "ESC RETURN TO BUILD", 1.15f, muted);
    if (showPlan_) drawPlan(canvas);
    drawPalette(canvas);

    char info[100];
    if (showPlan_)
        std::snprintf(info, sizeof(info), "LAYER %d / %d", layer_ - minLayer_ + 1, maxLayer_ - minLayer_ + 1);
    else if (hovered_)
    {
        const auto label = partLabels[hovered_->anchor.part + 1];
        std::snprintf(info, sizeof(info), "%.*s", static_cast<int>(label.size()), label.data());
    }
    else info[0] = '\0';
    canvas.text({24, placement.extra().y + 542}, info, 1.0f, accent);
    canvas.text({24, placement.extra().y + 563}, message_.empty() ? "ENTER TEST FLY" : message_, 1.0f, ink);

    const auto drawButton = [&](const Bounds& button, std::string_view label, bool primary = false) {
        const auto position = button.position;
        const bool highlighted = primary || button.contains(pointer_);
        const glm::vec4 fill = highlighted ? accent : glm::vec4{0.15f, 0.25f, 0.29f, 1};
        canvas.rectangle(position, button.size, fill);
        const auto textSize = canvas.measureText(label, 1.2f);
        canvas.text(position + (button.size - textSize) * 0.5f, label, 1.2f,
                    highlighted ? glm::vec4{0.04f, 0.10f, 0.12f, 1} : ink);
    };
    if (!showPlan_)
    {
        for (std::size_t i = 0; i < partLabels.size(); ++i)
            drawButton(partButton(i, placement), partLabels[i], (!activePart_ && i == 0) || (activePart_ && i == *activePart_ + 1));
        if (!physicsPreview_ && !previewStructure_ &&
            std::ranges::none_of(partMeshes_, [](const auto& mesh) { return bool(mesh); }))
            drawButton(placement.center(seedButton), "PLACE FIRST VOXEL", true);
    }
    drawButton(placement.right(newButton), confirmNew_ ? "CONFIRM NEW" : "NEW BLANK");
    drawButton(placement.bottomRight(loadButton), "LOAD");
    drawButton(placement.bottomRight(saveButton), "SAVE");
    drawButton(placement.bottomRight(flyButton), "TEST FLY", true);
}
