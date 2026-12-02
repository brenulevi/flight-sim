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

    struct Layout
    {
        float scale;
        glm::vec2 size;
        glm::vec2 offset;
    };

    Layout layout(glm::vec2 size)
    {
        const glm::vec2 ratios = size / workshopSize;
        const auto scale = std::min(ratios.x, ratios.y);
        const auto logical = size / scale;
        return {scale, logical, (logical - workshopSize) * 0.5f};
    }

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
    };

    constexpr float viewportTop = 133.0f;
    constexpr float viewportBottom = 504.0f;
    constexpr Bounds viewButton{{651, 25}, {125, 32}};
    constexpr Bounds loadButton{{451, 550}, {96, 30}};
    constexpr Bounds saveButton{{557, 550}, {96, 30}};
    constexpr Bounds flyButton{{663, 550}, {113, 30}};

    constexpr std::array<std::string_view, 8> partLabels{
        "AUTO", "BODY", "L WING", "R WING", "L ROLL", "R ROLL", "PITCH", "YAW"};
    constexpr std::array<std::string_view, 6> moduleLabels{
        "SEAT", "ENGINE", "NOSE GEAR", "LEFT GEAR", "RIGHT GEAR", "HINGE"};
    constexpr std::array<std::size_t, AircraftLayout::partCount> mirrorParts{0, 2, 1, 4, 3, 5, 6};

    Bounds partButton(std::size_t index)
    {
        return {{24 + 94.0f * index, 99}, {86, 26}};
    }

    Bounds moduleButton(std::size_t index)
    {
        return {{24 + 100.0f * index, 513}, {92, 25}};
    }

    constexpr Bounds previewButton{{632, 513}, {144, 25}};

    glm::vec3 reflected(glm::vec3 point)
    {
        return {-point.x, point.y, point.z};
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

std::optional<AircraftEditorScene::Face> AircraftEditorScene::pickFace(glm::vec2 windowSize, glm::vec2 cursor) const
{
    const auto normalized = glm::vec2{2, -2} * cursor / windowSize + glm::vec2{-1, 1};
    const auto inverse = glm::inverse(camera().projection(windowSize.x / windowSize.y) * camera().view());
    const auto farPoint = inverse * glm::vec4{normalized, 1, 1};
    const auto end = glm::vec3(farPoint) / farPoint.w;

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
    case Tool::voxels: return;
    case Tool::seat:
        changed = blueprint_->setSeat(face.anchor);
        message_ = changed ? "PILOT SEAT ATTACHED" : "SELECT A BODY VOXEL FOR THE SEAT";
        break;
    case Tool::engine:
        changed = blueprint_->setEngine(face.anchor, face.normal);
        message_ = changed ? "ENGINE AXIS SET FROM FACE" : "SELECT A BODY OR WING FACE";
        break;
    case Tool::noseGear:
    case Tool::leftGear:
    case Tool::rightGear:
        changed = blueprint_->setGear(static_cast<std::size_t>(tool_) - static_cast<std::size_t>(Tool::noseGear), face.anchor);
        message_ = changed ? "LANDING GEAR ATTACHED" : "SELECT A BODY OR WING VOXEL";
        if (changed) rebuildWheels();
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

    for (std::size_t i = 0; i < wheelMeshes_.size(); ++i)
    {
        const auto mount = blueprint_->layout().gear[i];
        if (mount && !blueprint_->part(mount->part).get(mount->cell)) continue;
        const auto hub = mount ? blueprint_->mountPoint(*mount) + glm::vec3{0, -0.95f, 0} : LandingGear::hubs[i];
        queue.push_back({*wheelMeshes_[i], *material_, glm::translate(glm::mat4{1}, hub), false});
    }

    const auto drawMarker = [&](glm::vec3 center, const Material& material, float scale) {
        const auto transform = glm::scale(glm::translate(glm::mat4{1}, center), glm::vec3{scale});
        queue.push_back({*previewMesh_, material, transform, false});
    };
    if (tool_ != Tool::voxels)
    {
        if (hovered_) drawMarker(blueprint_->mountPoint(hovered_->anchor) + hovered_->normal * 0.07f, *addMaterial_, 1.1f);
        if (hingeStart_) drawMarker(blueprint_->mountPoint(*hingeStart_), *addMaterial_, 1.3f);
    }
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
    pointer_ = cursor / placement.scale - placement.offset;
    const auto left = input.mouseButton(GLFW_MOUSE_BUTTON_LEFT);
    const auto right = input.mouseButton(GLFW_MOUSE_BUTTON_RIGHT);
    const auto middle = input.mouseButton(GLFW_MOUSE_BUTTON_MIDDLE);
    const auto pressed = [&](int key) { return input.key(key).pressed; };
    if (pressed(GLFW_KEY_F6))
    {
        frame.scenes.requestScene(flightSceneId);
        return;
    }

    if (pressed(GLFW_KEY_TAB) || (left.pressed && viewButton.contains(pointer_)))
    {
        showPlan_ = !showPlan_;
        orbiting_ = false;
    }
    if (pressed(GLFW_KEY_M)) mirror_ = !mirror_;
    for (int i = 1; i < static_cast<int>(AirplaneMesh::palette.size()); ++i)
        if (pressed(GLFW_KEY_0 + i)) materialIndex_ = static_cast<std::uint8_t>(i);

    const bool control = input.key(GLFW_KEY_LEFT_CONTROL).down || input.key(GLFW_KEY_RIGHT_CONTROL).down;
    if ((left.pressed && saveButton.contains(pointer_)) || (control && pressed(GLFW_KEY_S)))
    {
        try
        {
            blueprint_->save(blueprintFile);
            message_ = "SAVED AIRCRAFT.WINGS";
        }
        catch (const std::exception&) { message_ = "COULD NOT SAVE AIRCRAFT.WINGS"; }
    }
    if ((left.pressed && loadButton.contains(pointer_)) || (control && pressed(GLFW_KEY_O)))
    {
        try
        {
            *blueprint_ = AircraftBlueprint::load(blueprintFile);
            for (std::size_t part = 0; part < partMeshes_.size(); ++part) rebuildPart(part);
            rebuildWheels();
            previewStructure_.reset();
            hingeStart_.reset();
            message_ = "LOADED AIRCRAFT.WINGS";
        }
        catch (const std::exception&) { message_ = "AIRCRAFT.WINGS MISSING OR INVALID"; }
    }
    if ((left.pressed && flyButton.contains(pointer_)) || pressed(GLFW_KEY_ENTER))
    {
        if (blueprint_->flightReady()) frame.scenes.requestScene(aircraftTestFlightSceneId);
        else message_ = "CONNECT THE WINGS, BODY AND CONTROL HINGES";
        return;
    }

    const bool inView = cursor.x >= 0 && cursor.x < windowSize.x &&
                        pointer_.y >= viewportTop && pointer_.y < viewportBottom;
    const float scroll = inView ? static_cast<float>(input.scrollDelta().y) : 0.0f;
    preview_ = {};
    hovered_.reset();
    if (showPlan_)
    {
        const int layerStep = static_cast<int>(pressed(GLFW_KEY_RIGHT_BRACKET)) -
                              static_cast<int>(pressed(GLFW_KEY_LEFT_BRACKET)) + (scroll > 0) - (scroll < 0);
        layer_ = std::clamp(layer_ + layerStep, minLayer_, maxLayer_);
        return;
    }

    if (left.pressed)
    {
        for (std::size_t i = 0; i < partLabels.size(); ++i)
            if (partButton(i).contains(pointer_))
            {
                activePart_ = i ? std::optional{i - 1} : std::nullopt;
                tool_ = Tool::voxels;
                hingeStart_.reset();
                previewStructure_.reset();
                message_.clear();
                return;
            }
        for (std::size_t i = 0; i < moduleLabels.size(); ++i)
            if (moduleButton(i).contains(pointer_))
            {
                previewStructure_.reset();
                hingeStart_.reset();
                tool_ = static_cast<Tool>(i + 1);
                switch (tool_)
                {
                case Tool::seat: message_ = "CLICK A BODY VOXEL TO ANCHOR THE SEAT"; break;
                case Tool::engine: message_ = "CLICK A FACE TO SET THE THRUST DIRECTION"; break;
                case Tool::hinge:
                    if (activePart_ && *activePart_ >= 3) message_ = "CLICK TWO POINTS ALONG THE PARENT EDGE";
                    else
                    {
                        tool_ = Tool::voxels;
                        message_ = "SELECT A ROLL, PITCH OR YAW PART FIRST";
                    }
                    break;
                default: message_ = "CLICK A MOUNT   S TO TOGGLE STEERING"; break;
                }
                return;
            }
    }
    if ((left.pressed && previewButton.contains(pointer_)) || pressed(GLFW_KEY_P))
    {
        if (previewStructure_) previewStructure_.reset();
        else previewStructure_ = std::make_unique<AircraftStructure>(blueprint_.get());
        tool_ = Tool::voxels;
        hingeStart_.reset();
        message_ = previewStructure_ ? "CONTROL PREVIEW   P TO RESUME BUILDING" : "";
    }
    if (pressed(GLFW_KEY_S) && !control && tool_ >= Tool::noseGear && tool_ <= Tool::rightGear)
    {
        const auto wheel = static_cast<std::size_t>(tool_) - static_cast<std::size_t>(Tool::noseGear);
        blueprint_->toggleGearSteering(wheel);
        message_ = blueprint_->layout().steerableGear & (1u << wheel) ? "WHEEL STEERING ON" : "WHEEL STEERING OFF";
    }
    if (pressed(GLFW_KEY_ESCAPE))
    {
        tool_ = Tool::voxels;
        hingeStart_.reset();
        previewStructure_.reset();
        message_.clear();
    }
    if (pressed(GLFW_KEY_R) && activePart_ && *activePart_ >= 3 && blueprint_->reverseHinge(*activePart_ - 3))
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
    if (!hovered_) return;
    if (tool_ != Tool::voxels)
    {
        if (left.pressed) assignModule(*hovered_);
        return;
    }

    const bool shift = input.key(GLFW_KEY_LEFT_SHIFT).down || input.key(GLFW_KEY_RIGHT_SHIFT).down;
    if (shift && activePart_ && left.pressed)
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
    erasing_ = right.pressed || right.down || alt;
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

void AircraftEditorScene::drawPlan(UiCanvas& canvas, glm::vec2 offset) const
{
    canvas.rectangle(offset + glm::vec2{24, viewportTop}, {752, viewportBottom - viewportTop}, {0.055f, 0.10f, 0.13f, 1});
    canvas.line(offset + glm::vec2{400, 110}, offset + glm::vec2{400, 497}, 1, gridInk);
    canvas.text(offset + glm::vec2{385, 111}, "NOSE", 1.1f, muted);
    canvas.text(offset + glm::vec2{422, 484}, "TAIL", 1.1f, muted);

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

void AircraftEditorScene::draw(UiCanvas& canvas, const RenderView& view) const
{
    if (view.width <= 0 || view.height <= 0) return;
    const auto placement = layout({view.width, view.height});
    const auto offset = placement.offset;
    canvas.setSize(placement.size);
    canvas.rectangle({0, 0}, {placement.size.x, offset.y + viewportTop}, panel);
    canvas.rectangle({0, offset.y + viewportBottom}, {placement.size.x, placement.size.y - offset.y - viewportBottom}, panel);
    canvas.text(offset + glm::vec2{24, 19}, "AIRCRAFT WORKSHOP", 2.3f, ink);
    canvas.text(offset + glm::vec2{24, 53}, showPlan_ ? "2D PLAN VIEW    SCROLL OR [ ] TO CHANGE LAYER"
                                                     : "LEFT PLACE   RIGHT ERASE   SHIFT + LEFT ASSIGN   M MIRROR", 1.2f, muted);
    canvas.text(offset + glm::vec2{24, 75}, showPlan_ ? "TAB 3D BUILD    F6 STOCK FLIGHT"
                                                     : "MIDDLE ORBIT   SHIFT + MIDDLE PAN   SCROLL ZOOM   1-4 COLOR",
                1.15f, muted);
    if (showPlan_) drawPlan(canvas, offset);

    char info[100];
    if (showPlan_)
        std::snprintf(info, sizeof(info), "LAYER %d / %d", layer_ - minLayer_ + 1, maxLayer_ - minLayer_ + 1);
    else if (hovered_)
    {
        const auto label = partLabels[hovered_->anchor.part + 1];
        std::snprintf(info, sizeof(info), "%.*s    MIRROR %s", static_cast<int>(label.size()), label.data(), mirror_ ? "ON" : "OFF");
    }
    else std::snprintf(info, sizeof(info), "MIRROR %s", mirror_ ? "ON" : "OFF");
    canvas.text(offset + glm::vec2{24, showPlan_ ? 518.0f : 541.0f}, info, 1.0f, accent);
    canvas.text(offset + glm::vec2{24, 563}, message_.empty() ? "ENTER TEST FLY" : message_, 1.0f, ink);

    const auto drawButton = [&](const Bounds& button, std::string_view label, bool primary = false) {
        const auto position = offset + button.position;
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
            drawButton(partButton(i), partLabels[i], (!activePart_ && i == 0) || (activePart_ && i == *activePart_ + 1));
        for (std::size_t i = 0; i < moduleLabels.size(); ++i)
            drawButton(moduleButton(i), moduleLabels[i], i + 1 == static_cast<std::size_t>(tool_));
        drawButton(previewButton, previewStructure_ ? "RESUME BUILD" : "TEST CONTROLS", bool(previewStructure_));
        canvas.rectangle(offset + glm::vec2{402, 542}, {9, 9}, glm::vec4{AirplaneMesh::palette[materialIndex_], 1});
    }
    drawButton(viewButton, showPlan_ ? "3D BUILD" : "2D VIEW");
    drawButton(loadButton, "LOAD");
    drawButton(saveButton, "SAVE");
    drawButton(flyButton, "TEST FLY", true);
}
