#include "aircraft_editor_scene.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <glm/ext/matrix_transform.hpp>
#include <glm/gtc/constants.hpp>

#include "aircraft_editor_style.h"
#include "flight/airplane_mesh.h"
#include "flight/aircraft_structure.h"
#include "flight/landing_gear.h"
#include "rendering/material.h"
#include "rendering/vertex_buffer_layout.h"
#include "scene/scene_manager.h"
#include "scene_ids.h"
#include "ui/ui_canvas.h"
#include "world/world_assets.h"

using namespace workshop;

namespace
{
    constexpr std::size_t undoLimit = 80;

    bool down(const Input& input, int a, int b) { return input.key(a).down || input.key(b).down; }

    glm::vec3 outerPoint(glm::ivec3 cell)
    {
        return AircraftBlueprint::origin + glm::vec3{cell} * AircraftBlueprint::cellSize;
    }

    const std::array<glm::vec3, 256>& blockPalette()
    {
        static const auto palette = [] {
            std::array<glm::vec3, 256> result{};
            for (std::size_t i = 1; i < result.size(); ++i)
                result[i] = blockColors[static_cast<std::size_t>(voxelBlock(static_cast<std::uint8_t>(i)))];
            return result;
        }();
        return palette;
    }

    const std::array<glm::vec3, 256>& plainPalette()
    {
        static const auto palette = [] {
            std::array<glm::vec3, 256> result;
            result.fill(glm::vec3{0.92f});
            // Parts keep their block colors so they stand out from the surfaces.
            for (std::size_t i = 1; i < result.size(); ++i)
                if (moduleVoxel(static_cast<std::uint8_t>(i))) result[i] = blockPalette()[i] * 0.8f;
            return result;
        }();
        return palette;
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

bool AircraftEditorScene::Bounds::contains(glm::vec2 point) const
{
    return glm::all(glm::greaterThanEqual(point, position)) && glm::all(glm::lessThan(point, position + size));
}

AircraftEditorScene::AircraftEditorScene(std::shared_ptr<AircraftBlueprint> blueprint)
    : Scene(glm::radians(45.0f), 0.03f, 120.0f), blueprint_(std::move(blueprint)),
      platformGrid_(buildPlatformGrid()), material_(createVertexColorMaterial()),
      fixedMaterial_(std::make_shared<Material>(*material_)), addMaterial_(std::make_shared<Material>(*material_)),
      eraseMaterial_(std::make_shared<Material>(*material_)), replaceMaterial_(std::make_shared<Material>(*material_)),
      azimuth_(initialAzimuth), elevation_(initialElevation), distance_(initialDistance)
{
    environment_.sky.color = glm::vec3(backdrop);
    environment_.ambientLight = glm::vec3{0.59f, 0.64f, 0.68f};
    const auto lamp = entities_.create();
    entities_.emplace<Transform>(lamp, Transform{{0, 0, 0},
        glm::quatLookAtRH(glm::normalize(glm::vec3{-0.7f, -1.0f, 0.5f}), {0, 1, 0})});
    entities_.emplace<DirectionalLightComponent>(lamp, glm::vec3{0.40f, 0.40f, 0.36f}, 9.0f);

    fixedMaterial_->tint = {0.47f, 0.61f, 0.68f};
    addMaterial_->tint = {0.37f, 1.0f, 0.84f};
    eraseMaterial_->tint = {1.0f, 0.32f, 0.27f};
    replaceMaterial_->tint = {1.0f, 0.72f, 0.25f};
    for (const auto color : groupColors)
    {
        auto tinted = std::make_shared<Material>(*material_);
        tinted->tint = color;
        groupMaterials_.push_back(tinted);
    }
    VoxelGrid marker(glm::vec3{-AircraftBlueprint::cellSize / 2}, {1, 1, 1}, AircraftBlueprint::cellSize);
    marker.set({0, 0, 0}, encodeVoxel(BlockType::frame, 5));
    markerMesh_ = AirplaneMesh::uploadVoxels(marker);
    propellerMesh_ = AirplaneMesh::propeller();
    cutLayer_ = AircraftBlueprint::size.x / 2 - 1;
    rebuildMeshes();
    refreshReport();
    updateCamera();
    addRenderSource([this](RenderQueue& queue) { submitWorkshop(queue); });
    addUiLayer([this](UiCanvas& canvas, const RenderView& view) { draw(canvas, view); });
    message_ = "STRUCTURE BUILDS THE AIRFRAME   PARTS ADDS ENGINES, TANKS, AMMO AND THE PILOT   ENTER TO TEST FLY";
}

AircraftEditorScene::~AircraftEditorScene() = default;

AircraftEditorScene::Layout AircraftEditorScene::layout(glm::vec2 windowSize) const
{
    const auto ratios = windowSize / designSize;
    const float scale = std::min(ratios.x, ratios.y);
    const auto size = windowSize / scale;
    return {scale, size, {{leftWidth, topHeight}, {size.x - leftWidth - rightWidth, size.y - topHeight - statusHeight}}};
}

const AircraftReport& AircraftEditorScene::report() const
{
    if (!report_ || reportDirty_) refreshReport();
    return *report_;
}

void AircraftEditorScene::refreshReport() const
{
    structure_ = std::make_unique<AircraftStructure>(blueprint_.get());
    report_ = std::make_unique<AircraftReport>(analyzeAircraft(*blueprint_, *structure_));
    reportDirty_ = false;
}

bool AircraftEditorScene::hidden(glm::ivec3 cell) const
{
    return cutAxis_ && cell[*cutAxis_] > cutLayer_;
}

void AircraftEditorScene::rebuildMeshes()
{
    const std::span<const glm::vec3> palette = view_ == View::blocks ? std::span<const glm::vec3>(blockPalette())
                                              : view_ == View::groups ? std::span<const glm::vec3>(plainPalette())
                                                                      : std::span<const glm::vec3>(AirplaneMesh::voxelColors());
    partMeshes_.assign(blueprint_->partCount(), nullptr);
    partGrids_.clear();
    for (std::size_t i = 0; i < partMeshes_.size(); ++i)
    {
        auto& grid = partGrids_.emplace_back(blueprint_->part(i));
        if (cutAxis_)
        {
            const auto extent = grid.size();
            for (int z = 0; z < extent.z; ++z)
                for (int y = 0; y < extent.y; ++y)
                    for (int x = 0; x < extent.x; ++x)
                        if (grid.get({x, y, z}) && hidden(blueprint_->cellAt(grid.center({x, y, z})))) grid.set({x, y, z}, 0);
        }
        if (grid.count()) partMeshes_[i] = AirplaneMesh::uploadVoxels(grid, {}, palette);
    }
    loadoutCapacity_ = blueprint_->loadoutCapacity();
    meshesDirty_ = false;
}

const Mesh& AircraftEditorScene::wheelMesh(float strut) const
{
    const int key = static_cast<int>(std::lround(strut * 100.0f));
    auto& mesh = wheelMeshes_[key];
    if (!mesh) mesh = AirplaneMesh::landingGear(strut);
    return *mesh;
}

void AircraftEditorScene::updateCamera()
{
    const float horizontal = distance_ * std::cos(elevation_);
    camera().lookAt(focus_ + glm::vec3{horizontal * std::sin(azimuth_), distance_ * std::sin(elevation_),
                                      -horizontal * std::cos(azimuth_)}, focus_);
}

void AircraftEditorScene::frameCamera(float azimuth, float elevation)
{
    azimuth_ = azimuth;
    elevation_ = elevation;
    distance_ = initialDistance;
    focus_ = glm::vec3{0, 0, -0.3f};
    updateCamera();
}

glm::vec3 AircraftEditorScene::rayEnd(glm::vec2 windowSize, glm::vec2 cursor) const
{
    const auto normalized = glm::vec2{2, -2} * cursor / windowSize + glm::vec2{-1, 1};
    const auto inverse = glm::inverse(camera().projection(windowSize.x / windowSize.y) * camera().view());
    const auto farPoint = inverse * glm::vec4{normalized, 1, 1};
    return glm::vec3(farPoint) / farPoint.w;
}

std::optional<AircraftEditorScene::Hover> AircraftEditorScene::pick(glm::vec2 windowSize, glm::vec2 cursor) const
{
    const auto hit = traceVoxels(camera().position(), rayEnd(windowSize, cursor));
    if (!hit) return std::nullopt;
    return Hover{hit->cell, hit->normal};
}

std::optional<glm::ivec3> AircraftEditorScene::planeCell(glm::vec2 windowSize, glm::vec2 cursor, const Stroke& stroke) const
{
    auto origin = camera().position();
    auto direction = glm::normalize(rayEnd(windowSize, cursor) - origin);
    if (stroke.group && structure_ && stroke.group < structure_->partCount())
    {
        const auto pivot = structure_->pivots()[stroke.group];
        const auto inverse = glm::conjugate(blueprint_->layout().controls[stroke.group - 1].rotation);
        origin = pivot + inverse * (origin - pivot);
        direction = inverse * direction;
    }
    if (std::abs(direction[stroke.axis]) < 1e-4f) return std::nullopt;
    const float plane = AircraftBlueprint::origin[stroke.axis] + (static_cast<float>(stroke.layer) + 0.5f) * AircraftBlueprint::cellSize;
    const float distance = (plane - origin[stroke.axis]) / direction[stroke.axis];
    if (distance <= 0) return std::nullopt;
    auto cell = blueprint_->cellAt(origin + direction * distance);
    cell[stroke.axis] = stroke.layer;
    if (!blueprint_->inBounds(cell)) return std::nullopt;
    return cell;
}

void AircraftEditorScene::beginEdit()
{
    pending_ = blueprint_->snapshot();
}

void AircraftEditorScene::edited()
{
    if (pending_)
    {
        undo_.push_back(std::move(*pending_));
        if (undo_.size() > undoLimit) undo_.erase(undo_.begin());
        redo_.clear();
        pending_.reset();
    }
    meshesDirty_ = true;
    reportDirty_ = true;
    sinceEdit_ = 0;
}

void AircraftEditorScene::undo()
{
    cancelMove();
    if (undo_.empty())
    {
        message_ = "NOTHING TO UNDO";
        return;
    }
    redo_.push_back(blueprint_->snapshot());
    blueprint_->restore(undo_.back());
    undo_.pop_back();
    meshesDirty_ = reportDirty_ = true;
    message_ = "UNDONE";
}

void AircraftEditorScene::redo()
{
    cancelMove();
    if (redo_.empty())
    {
        message_ = "NOTHING TO REDO";
        return;
    }
    undo_.push_back(blueprint_->snapshot());
    blueprint_->restore(redo_.back());
    redo_.pop_back();
    meshesDirty_ = reportDirty_ = true;
    message_ = "REDONE";
}

void AircraftEditorScene::replaceDesign(AircraftBlueprint design, std::string message)
{
    cancelMove();
    beginEdit();
    *blueprint_ = std::move(design);
    selectedControl_.reset();
    selectedModule_.reset();
    selectedPropeller_.reset();
    selectedWheel_.reset();
    boxStart_.reset();
    lineStart_.reset();
    hingeStart_.reset();
    clearSelection();
    testing_ = false;
    edited();
    message_ = std::move(message);
}

void AircraftEditorScene::startDesign(std::optional<std::uint8_t> engine)
{
    choosingEngine_ = false;
    auto blank = AircraftBlueprint::blank();
    const int center = blank.cellAt({AircraftBlueprint::cellSize * 0.5f, 0, 0}).x;
    if (engine)
    {
        // The engine sits on the centerline with its front a little ahead of the origin.
        ModuleMount module{*engine};
        const auto size = module.size();
        module.cell = {center - size.x / 2, blank.cellAt({0, 0.05f, 0}).y - size.y / 2, blank.cellAt({0, 0, -1.6f}).z};
        blank.addModule(module);
        replaceDesign(std::move(blank), "BUILD THE AIRFRAME AROUND THE " + std::string(module.info().name) +
                                        "   THEN ADD THE PILOT, A TANK AND A PROPELLER FROM PARTS");
        setMode(Mode::structure);
        frameCamera(initialAzimuth, initialElevation);
        focus_ = blueprint_->center(module.cell) + glm::vec3(size) * (AircraftBlueprint::cellSize * 0.5f);
        distance_ = 5.0f;
    }
    else
    {
        // Two seed voxels straddle the centerline so mirrored building stays symmetric.
        for (const float x : {-0.05f, 0.05f}) blank.setVoxel(blank.cellAt({x, 0.05f, 0.05f}), encodeVoxel(BlockType::frame, color_));
        replaceDesign(std::move(blank), "GLIDER   CLICK OR DRAG ON THE SEED TO BUILD   MIRROR KEEPS IT SYMMETRIC");
        setMode(Mode::structure);
        frameCamera(initialAzimuth, initialElevation);
        distance_ = 4.0f;
    }
    updateCamera();
}

void AircraftEditorScene::changeLoadout(const AircraftLoadout& loadout)
{
    if (blueprint_->layout().loadout == loadout) return;
    beginEdit();
    blueprint_->setLoadout(loadout);
    edited();
}

void AircraftEditorScene::setMode(Mode mode)
{
    if (mode != mode_) cancelMove();
    mode_ = mode;
    renaming_ = false;
    testing_ = false;
    selectTool(mode == Mode::structure ? Tool::place : mode == Mode::controls && blueprint_->layout().controls.empty() ? Tool::assign : Tool::pointer);
    if (mode == Mode::loadout) message_ = "PICK THE AMMUNITION AND HOW MUCH AMMO AND FUEL TO CARRY   PARTS SET THE CAPACITY";
    if (mode == Mode::parts && !blueprint_->layout().pilot()) message_ = "PICK A PART FROM THE LIBRARY   EVERY AIRCRAFT NEEDS A PILOT";
}

void AircraftEditorScene::handleKeys(const Input& input, bool shift, bool control)
{
    const auto pressed = [&](int key) { return input.key(key).pressed; };
    if (choosingEngine_)
    {
        if (pressed(GLFW_KEY_ESCAPE)) choosingEngine_ = false;
        return;
    }
    if (control)
    {
        if (pressed(GLFW_KEY_Z)) shift ? redo() : undo();
        if (pressed(GLFW_KEY_Y)) redo();
        if (pressed(GLFW_KEY_S))
        {
            try
            {
                blueprint_->save(blueprintFile);
                message_ = "SAVED AIRCRAFT.WINGS";
            }
            catch (const std::exception&) { message_ = "COULD NOT SAVE AIRCRAFT.WINGS"; }
        }
        if (pressed(GLFW_KEY_O))
        {
            try { replaceDesign(AircraftBlueprint::load(blueprintFile), "LOADED AIRCRAFT.WINGS"); }
            catch (const std::exception&) { message_ = "AIRCRAFT.WINGS MISSING OR INVALID"; }
        }
    }
    // Arrows and Page Up/Down move the selection; Ctrl copies it instead.
    if (mode_ == Mode::structure && selection_)
        for (const auto& [key, step] : {std::pair{GLFW_KEY_LEFT, glm::ivec3{-1, 0, 0}}, std::pair{GLFW_KEY_RIGHT, glm::ivec3{1, 0, 0}},
                                        std::pair{GLFW_KEY_UP, glm::ivec3{0, 0, -1}}, std::pair{GLFW_KEY_DOWN, glm::ivec3{0, 0, 1}},
                                        std::pair{GLFW_KEY_PAGE_UP, glm::ivec3{0, 1, 0}}, std::pair{GLFW_KEY_PAGE_DOWN, glm::ivec3{0, -1, 0}}})
            if (pressed(key)) moveSelection(step, control);
    if (control) return;

    for (const auto& info : tools)
        if (info.mode == mode_ && pressed(info.key)) selectTool(info.tool);
    if (pressed(GLFW_KEY_TAB)) setMode(static_cast<Mode>((static_cast<int>(mode_) + (shift ? 3 : 1)) % 4));
    if (pressed(GLFW_KEY_M)) mirror_ = !mirror_;
    if (pressed(GLFW_KEY_X))
    {
        view_ = static_cast<View>((static_cast<int>(view_) + 1) % 3);
        meshesDirty_ = true;
    }
    if (pressed(GLFW_KEY_O)) overlay_ = !overlay_;
    if (pressed(GLFW_KEY_K))
    {
        cutAxis_ = !cutAxis_ ? std::optional{0} : *cutAxis_ == 2 ? std::nullopt : std::optional{*cutAxis_ + 1};
        if (cutAxis_) cutLayer_ = AircraftBlueprint::size[*cutAxis_] / 2 - 1;
        meshesDirty_ = true;
    }
    if (cutAxis_)
        for (const auto& [key, step] : {std::pair{GLFW_KEY_COMMA, -1}, std::pair{GLFW_KEY_PERIOD, 1}})
            if (pressed(key))
            {
                cutLayer_ = std::clamp(cutLayer_ + step, 0, AircraftBlueprint::size[*cutAxis_] - 1);
                meshesDirty_ = true;
            }
    if (mode_ == Mode::controls && pressed(GLFW_KEY_P))
    {
        testing_ = !testing_;
        testTime_ = 0;
        message_ = testing_ ? "MOVING EACH CONTROL AXIS IN TURN   P TO STOP" : "";
    }
    if (mode_ == Mode::structure)
    {
        for (std::size_t i = 0; i < buildBlocks.size(); ++i)
            if (pressed(GLFW_KEY_1 + static_cast<int>(i))) block_ = buildBlocks[i];
        if (pressed(GLFW_KEY_LEFT_BRACKET)) brushRadius_ = std::max(brushRadius_ - 1, 0);
        if (pressed(GLFW_KEY_RIGHT_BRACKET)) brushRadius_ = std::min(brushRadius_ + 1, 2);
    }
    if (pressed(GLFW_KEY_7)) frameCamera(glm::pi<float>(), 1.50f);
    if (pressed(GLFW_KEY_8)) frameCamera(0.0f, 0.04f);
    if (pressed(GLFW_KEY_9)) frameCamera(glm::half_pi<float>(), 0.04f);
    if (pressed(GLFW_KEY_HOME)) frameCamera(initialAzimuth, initialElevation);

    const auto& layout = blueprint_->layout();
    if (mode_ == Mode::parts)
    {
        if (pressed(GLFW_KEY_R))
        {
            if (tool_ == Tool::module)
            {
                if (moduleModels[moduleModel_].kind != ModuleKind::pilot) moduleOrientation_ = static_cast<std::uint8_t>((moduleOrientation_ + 1) % 3);
                constexpr std::array<const char*, 3> lengthAxes{"Z", "X", "Y"};
                message_ = format("%s RUNS ALONG %s", std::string(moduleModels[moduleModel_].name).c_str(), lengthAxes[moduleOrientation_]);
            }
            else if (selectedModule_ && *selectedModule_ < layout.modules.size()) turnModule(*selectedModule_);
            else if (selectedPropeller_ && *selectedPropeller_ < layout.propellers.size())
            {
                beginEdit();
                blueprint_->propeller(*selectedPropeller_).direction *= -1.0f;
                edited();
                message_ = "THRUST REVERSED";
            }
        }
        const bool wheel = selectedWheel_ && *selectedWheel_ < layout.wheels.size();
        if (wheel && pressed(GLFW_KEY_S))
        {
            beginEdit();
            blueprint_->wheel(*selectedWheel_).steerable = !blueprint_->wheel(*selectedWheel_).steerable;
            edited();
            message_ = blueprint_->layout().wheels[*selectedWheel_].steerable ? "WHEEL STEERS" : "WHEEL FIXED";
        }
        for (const auto& [key, step] : {std::pair{GLFW_KEY_LEFT_BRACKET, -0.05f}, std::pair{GLFW_KEY_RIGHT_BRACKET, 0.05f}})
            if (wheel && pressed(key))
            {
                beginEdit();
                auto& mount = blueprint_->wheel(*selectedWheel_);
                mount.strut = std::clamp(mount.strut + step, 0.3f, 2.0f);
                edited();
            }
        if (selectedModule_ && *selectedModule_ < layout.modules.size() && pressed(GLFW_KEY_G)) pickUpModule(*selectedModule_);
    }
    if (pressed(GLFW_KEY_DELETE)) deleteSelection();
    if (pressed(GLFW_KEY_ESCAPE))
    {
        if (moveOrigin_)
        {
            cancelMove();
            message_ = "MOVE CANCELED";
        }
        else if (tool_ == Tool::module) selectTool(Tool::pointer);
        boxStart_.reset();
        lineStart_.reset();
        hingeStart_.reset();
        selectStart_.reset();
        testing_ = false;
        confirmNew_ = false;
    }
    if (pressed(GLFW_KEY_ENTER) || pressed(GLFW_KEY_KP_ENTER))
    {
        if (report().flightReady) requestedFlight_ = true;
        else message_ = report().warnings.empty() ? "THE DESIGN IS NOT READY" : report().warnings.front();
    }
}

void AircraftEditorScene::update(const SceneUpdate& frame)
{
    if (frame.inputWidth <= 0 || frame.inputHeight <= 0) return;
    const auto& input = frame.input;
    const glm::vec2 windowSize{frame.inputWidth, frame.inputHeight};
    placement_ = layout(windowSize);
    const auto cursor = glm::vec2(input.cursorPosition());
    const auto previousPointer = pointer_;
    pointer_ = cursor / placement_.scale;
    const auto left = input.mouseButton(GLFW_MOUSE_BUTTON_LEFT);
    const auto right = input.mouseButton(GLFW_MOUSE_BUTTON_RIGHT);
    const auto middle = input.mouseButton(GLFW_MOUSE_BUTTON_MIDDLE);
    const bool shift = down(input, GLFW_KEY_LEFT_SHIFT, GLFW_KEY_RIGHT_SHIFT);
    const bool control = down(input, GLFW_KEY_LEFT_CONTROL, GLFW_KEY_RIGHT_CONTROL);
    const bool alt = down(input, GLFW_KEY_LEFT_ALT, GLFW_KEY_RIGHT_ALT);
    if (rotationDrag_)
    {
        updateRotation(!left.down, input.key(GLFW_KEY_ESCAPE).pressed, shift);
        if (meshesDirty_) rebuildMeshes();
        if (reportDirty_) refreshReport();
        buildButtons(placement_);
        return;
    }
    sinceEdit_ += frame.deltaSeconds;
    if (testing_) testTime_ += frame.deltaSeconds;
    requestedFlight_ = false;

    if (renaming_ && selectedControl_ && *selectedControl_ < blueprint_->layout().controls.size())
    {
        auto name = blueprint_->layout().controls[*selectedControl_].name;
        const auto before = name;
        for (const char32_t c : input.text())
            if (c < 128 && name.size() < 14 && (std::isalnum(static_cast<int>(c)) || c == ' ' || c == '-'))
                name.push_back(static_cast<char>(std::toupper(static_cast<int>(c))));
        if (input.key(GLFW_KEY_BACKSPACE).pressed && !name.empty()) name.pop_back();
        if (name != before)
        {
            // One undo step per rename.
            if (!renameRecorded_) beginEdit();
            renameRecorded_ = true;
            blueprint_->control(*selectedControl_).name = name;
            edited();
        }
        if (input.key(GLFW_KEY_ENTER).pressed || input.key(GLFW_KEY_ESCAPE).pressed) renaming_ = false;
    }
    else
    {
        renaming_ = false;
        renameRecorded_ = false;
        handleKeys(input, shift, control);
    }
    if (input.key(GLFW_KEY_F6).pressed)
    {
        cancelMove();
        frame.scenes.requestScene(flightSceneId);
        return;
    }

    buildButtons(placement_);
    bool consumed = false;
    if (left.pressed)
    {
        const bool confirming = confirmNew_;
        const std::size_t first = choosingEngine_ ? modalStart_ : 0;
        for (auto i = buttons_.size(); i-- > first;)
        {
            auto& button = buttons_[i];
            if (button.enabled && button.bounds.contains(pointer_))
            {
                const auto action = button.action;
                action();
                consumed = true;
                break;
            }
        }
        // Any other click cancels a pending NEW.
        if (confirming && confirmNew_) confirmNew_ = false;
    }
    if (requestedFlight_)
    {
        cancelMove();
        frame.scenes.requestScene(aircraftTestFlightSceneId);
        return;
    }

    const bool inView = !choosingEngine_ && placement_.viewport.contains(pointer_);
    const float scroll = inView ? static_cast<float>(input.scrollDelta().y) : 0.0f;
    distance_ = std::clamp(distance_ * std::exp(-scroll * 0.14f), 1.3f, 40.0f);
    if (middle.pressed && inView) orbiting_ = true;
    if (!middle.down) orbiting_ = false;
    const auto delta = pointer_ - previousPointer;
    if (orbiting_ && !middle.pressed)
    {
        if (shift)
        {
            const auto& view = camera().view();
            const glm::vec3 rightAxis{view[0][0], view[1][0], view[2][0]};
            const glm::vec3 upAxis{view[0][1], view[1][1], view[2][1]};
            focus_ += (-rightAxis * delta.x + upAxis * delta.y) * (distance_ * 0.0015f);
            focus_ = glm::clamp(focus_, glm::vec3{-8, -3, -8}, glm::vec3{8, 3, 8});
        }
        else
        {
            azimuth_ = std::remainder(azimuth_ - delta.x * 0.008f, glm::two_pi<float>());
            elevation_ = std::clamp(elevation_ + delta.y * 0.008f, -1.50f, 1.50f);
        }
    }
    updateCamera();

    hover_.reset();
    preview_.clear();
    placement3d_.reset();
    if (!left.down && !right.down) stroke_.reset();
    if (!orbiting_ && !consumed && left.pressed && inView)
    {
        consumed = snapViewAxis(placement_);
        if (!consumed && tool_ == Tool::pointer && mode_ != Mode::structure)
        {
            if (!testing_) rotationDrag_ = pickRotationHandle(placement_);
            if (!testing_ && !rotationDrag_) selectPart(windowSize, cursor);
            consumed = true;
        }
    }
    const bool interactive = !testing_ && tool_ != Tool::pointer && mode_ != Mode::loadout;
    if (interactive && !orbiting_ && !consumed && inView)
    {
        hover_ = pick(windowSize, cursor);
        if ((left.pressed || right.pressed) && hover_)
        {
            if (alt && left.pressed && mode_ == Mode::structure)
            {
                const auto value = blueprint_->voxel(hover_->cell);
                if (!moduleVoxel(value)) block_ = voxelBlock(value);
                color_ = voxelColor(value);
                message_ = "PICKED " + std::string(voxelInfo(value).name) + " AND ITS COLOR";
            }
            else useTool(*hover_, left.pressed, right.pressed, shift);
        }
        else if (stroke_ && (left.down || right.down))
        {
            if (tool_ == Tool::place || tool_ == Tool::erase)
            {
                if (const auto cell = planeCell(windowSize, cursor, *stroke_))
                {
                    const bool changed = stroke_->erase ? eraseStamp(*cell) : placeStamp(*cell, stroke_->group);
                    if (changed) edited();
                }
            }
            else if (hover_ && tool_ == Tool::paint && paintStamp(hover_->cell, shift)) edited();
            else if (hover_ && tool_ == Tool::assign && selectedControl_ &&
                     assign(hover_->cell, stroke_->erase ? 0 : static_cast<std::uint8_t>(*selectedControl_ + 1))) edited();
        }
        if (hover_ && !stroke_ && (tool_ == Tool::place || tool_ == Tool::erase || tool_ == Tool::paint))
        {
            const bool removing = tool_ == Tool::erase || (tool_ == Tool::place && right.down);
            const auto target = removing || tool_ == Tool::paint ? hover_->cell : hover_->cell + glm::ivec3(hover_->normal);
            const auto group = blueprint_->group(hover_->cell);
            for (const auto cell : stamp(target))
            {
                const auto value = blueprint_->inBounds(cell) ? blueprint_->voxel(cell) : std::uint8_t{0};
                if (!blueprint_->inBounds(cell) || moduleVoxel(value) || (tool_ == Tool::place && !removing) == (value != 0)) continue;
                preview_.emplace_back(cell, group);
                if (mirror_)
                    if (const auto mirror = mirrored(cell))
                        preview_.emplace_back(*mirror, tool_ == Tool::place && !removing ? mirrorGroup(group, false) : blueprint_->group(*mirror));
            }
            previewErase_ = removing;
        }
        if (hover_ && lineStart_)
        {
            const auto end = lineErase_ ? hover_->cell : hover_->cell + glm::ivec3(hover_->normal);
            for (const auto cell : lineCells(*lineStart_, end)) preview_.emplace_back(cell, 0);
            previewErase_ = lineErase_;
        }
        if (hover_ && tool_ == Tool::module) placement3d_ = modulePlacement(*hover_, shift);
    }
    if (!left.down && !right.down) pending_.reset();

    const auto& layout = blueprint_->layout();
    if (selectedControl_ && *selectedControl_ >= layout.controls.size()) selectedControl_.reset();
    if (selectedModule_ && *selectedModule_ >= layout.modules.size()) selectedModule_.reset();
    if (selectedPropeller_ && *selectedPropeller_ >= layout.propellers.size()) selectedPropeller_.reset();
    if (selectedWheel_ && *selectedWheel_ >= layout.wheels.size()) selectedWheel_.reset();
    if (meshesDirty_) rebuildMeshes();
    if (reportDirty_ && !stroke_ && sinceEdit_ > 0.2f) refreshReport();
    buildButtons(placement_);
}

void AircraftEditorScene::submitWorkshop(RenderQueue& queue) const
{
    if (camera().position().y > -1.75f) queue.push_back({*platformGrid_, *material_, glm::mat4{1}, false});
    ControlSurfaces commands;
    const bool hasPivots = structure_ && structure_->partCount() == partMeshes_.size();
    const bool animate = testing_ && hasPivots;
    if (animate)
    {
        const float phase = std::fmod(testTime_, 4.5f);
        const float value = std::sin(glm::two_pi<float>() * phase / 1.5f);
        const int which = static_cast<int>(phase / 1.5f);
        (which == 0 ? commands.elevator : which == 1 ? commands.aileron : commands.rudder) = value;
    }
    for (std::size_t part = 0; part < partMeshes_.size(); ++part)
    {
        if (!partMeshes_[part]) continue;
        glm::mat4 transform{1};
        if (part > 0 && hasPivots)
        {
            const auto pivot = structure_->pivots()[part];
            const auto rotation = animate ? structure_->controlRotation(part, commands) :
                previewRotation({PartKind::control, part - 1}, blueprint_->layout().controls[part - 1].rotation);
            if (rotation != neutralPartRotation)
                transform = glm::translate(glm::mat4{1}, pivot) * glm::mat4_cast(rotation) * glm::translate(glm::mat4{1}, -pivot);
        }
        const Material* material = material_.get();
        if (view_ == View::groups) material = part == 0 ? fixedMaterial_.get() : groupMaterials_[(part - 1) % groupMaterials_.size()].get();
        else if (mode_ == Mode::controls && !testing_ && selectedControl_ && part == *selectedControl_ + 1) material = addMaterial_.get();
        queue.push_back({*partMeshes_[part], *material, transform, false});
    }

    const auto& layout = blueprint_->layout();
    const auto submitPropeller = [&](const PropellerMount& propeller, const Material& material) {
        const auto pose = AirplaneMesh::propellerTransform(blueprint_->mountPosition(propeller.cell), propeller);
        queue.push_back({*propellerMesh_, material, glm::translate(glm::mat4{1}, pose.position) * glm::mat4_cast(pose.rotation), false});
    };
    for (std::size_t i = 0; i < layout.propellers.size(); ++i)
    {
        if (hidden(layout.propellers[i].cell)) continue;
        auto propeller = layout.propellers[i];
        propeller.rotation = previewRotation({PartKind::propeller, i}, propeller.rotation);
        submitPropeller(propeller, selectedPropeller_ == i ? *addMaterial_ : *material_);
    }
    for (std::size_t i = 0; i < layout.wheels.size(); ++i)
        if (blueprint_->wheelHub(i) && !hidden(layout.wheels[i].cell))
        {
            const auto& mount = layout.wheels[i];
            const auto rotation = previewRotation({PartKind::wheel, i}, mount.rotation);
            const auto hub = blueprint_->mountPosition(mount.cell) + rotation * glm::vec3{0, -mount.strut, 0};
            const auto& material = selectedWheel_ == i ? *addMaterial_ : *material_;
            queue.push_back({wheelMesh(mount.strut), material, glm::translate(glm::mat4{1}, hub) * glm::mat4_cast(rotation), false});
        }
    if (tool_ == Tool::propeller && hover_ && blueprint_->mountable(hover_->cell) &&
        layout.propellers.size() < AircraftLayout::maxPropellers &&
        std::ranges::none_of(layout.propellers, [&](const auto& propeller) { return propeller.cell == hover_->cell; }))
        submitPropeller({hover_->cell, hover_->normal, hover_->normal}, *addMaterial_);

    const auto marker = [&](glm::vec3 center, const Material& material, float scale, std::size_t group = 0) {
        auto transform = glm::translate(glm::mat4{1}, center);
        if (group && hasPivots && group < structure_->partCount())
        {
            const auto pivot = structure_->pivots()[group];
            const auto rotation = layout.controls[group - 1].rotation;
            transform = glm::translate(glm::mat4{1}, pivot + rotation * (center - pivot)) * glm::mat4_cast(rotation);
        }
        queue.push_back({*markerMesh_, material, glm::scale(transform, glm::vec3{scale}), false});
    };
    for (const auto& [cell, group] : preview_)
        marker(blueprint_->center(cell), previewErase_ ? *eraseMaterial_ : *addMaterial_, previewErase_ ? 1.05f : 0.94f, group);
    if (boxStart_) marker(blueprint_->center(*boxStart_), boxErase_ ? *eraseMaterial_ : *addMaterial_, 1.3f);
    if (lineStart_) marker(blueprint_->center(*lineStart_), lineErase_ ? *eraseMaterial_ : *addMaterial_, 1.3f);
    if (selectStart_) marker(blueprint_->center(*selectStart_), *addMaterial_, 1.3f);
    if (hingeStart_) marker(*hingeStart_, *addMaterial_, 1.3f);
    if (hover_ && (tool_ == Tool::wheel || tool_ == Tool::hinge || tool_ == Tool::fill || tool_ == Tool::select))
        marker(blueprint_->center(hover_->cell) + hover_->normal * 0.06f, *addMaterial_, 1.1f);
    if (placement3d_)
    {
        const auto& material = placement3d_->blocked ? *eraseMaterial_ : placement3d_->replaces ? *replaceMaterial_ : *addMaterial_;
        for (const auto& module : {std::optional{placement3d_->module}, placement3d_->mirror})
            if (module)
            {
                const auto size = glm::vec3(module->size());
                const auto center = outerPoint(module->cell) + size * (AircraftBlueprint::cellSize * 0.5f);
                queue.push_back({*markerMesh_, material, glm::scale(glm::translate(glm::mat4{1}, center), size * 0.98f), false});
            }
    }
}

void AircraftEditorScene::drawOverlay(UiCanvas& canvas, const RenderView& view, const Layout& placement) const
{
    const auto viewProjection = view.viewProjection();
    const auto project = [&](glm::vec3 point) -> std::optional<glm::vec2> {
        const auto clip = viewProjection * glm::vec4{point, 1.0f};
        if (clip.w <= 0.03f || std::abs(clip.z) > clip.w) return std::nullopt;
        return placement.size * (glm::vec2{0.5f} + glm::vec2{0.5f, -0.5f} * glm::vec2(clip) / clip.w);
    };
    const auto line = [&](glm::vec3 a, glm::vec3 b, float width, glm::vec4 color) {
        const auto start = project(a), end = project(b);
        if (start && end && glm::distance(*start, *end) > 0.01f) canvas.line(*start, *end, width, color);
    };
    const auto box = [&](glm::ivec3 first, glm::ivec3 last, glm::vec4 color, float width = 1.5f) {
        const auto low = outerPoint(glm::min(first, last));
        const auto high = outerPoint(glm::max(first, last) + 1);
        for (int a = 0; a < 3; ++a)
            for (int b = 0; b < 4; ++b)
            {
                glm::vec3 from = low, to = low;
                const int u = (a + 1) % 3, v = (a + 2) % 3;
                from[u] = to[u] = (b & 1) ? high[u] : low[u];
                from[v] = to[v] = (b & 2) ? high[v] : low[v];
                to[a] = high[a];
                line(from, to, width, color);
            }
    };
    const auto marker = [&](glm::vec3 point, std::string_view label, glm::vec4 color, float radius, float labelOffset = 0) {
        if (const auto p = project(point))
        {
            canvas.circle(*p, radius, 1.8f, color, 18);
            canvas.line(*p - glm::vec2{radius * 0.6f, 0}, *p + glm::vec2{radius * 0.6f, 0}, 1.2f, color);
            canvas.line(*p - glm::vec2{0, radius * 0.6f}, *p + glm::vec2{0, radius * 0.6f}, 1.2f, color);
            if (!label.empty())
            {
                // Markers often sit close together; their labels fan out to the side.
                const glm::vec2 at = *p + glm::vec2{radius + 18, labelOffset - 4};
                if (labelOffset != 0) canvas.line(*p + glm::vec2{radius, 0}, at + glm::vec2{-2, 4}, 1.0f, color);
                canvas.text(labelOffset != 0 ? at : *p + glm::vec2{radius + 4, -4}, label, 1.05f, color);
            }
        }
    };
    const auto arrow = [&](glm::vec3 point, glm::vec3 force, glm::vec4 color, float metersPerNewton) {
        const float magnitude = glm::length(force);
        if (magnitude < 1.0f) return;
        const auto start = project(point), end = project(point + force * (std::min(magnitude * metersPerNewton, 3.0f) / magnitude));
        if (!start || !end || glm::distance(*start, *end) < 2.0f) return;
        const auto axis = glm::normalize(*end - *start);
        const glm::vec2 perpendicular{-axis.y, axis.x};
        canvas.line(*start, *end, 1.7f, color);
        const auto base = *end - axis * std::min(7.0f, glm::distance(*start, *end));
        canvas.triangle(*end, base + perpendicular * 3.0f, base - perpendicular * 3.0f, color);
    };

    const auto& layout = blueprint_->layout();
    if (boxStart_ && hover_) box(*boxStart_, boxErase_ ? hover_->cell : hover_->cell + glm::ivec3(hover_->normal), boxErase_ ? danger : accent);
    if (selectStart_ && hover_) box(*selectStart_, hover_->cell, accent);
    if (selection_) box(selection_->low, selection_->high, caution, 2.0f);
    if (selectedModule_ && *selectedModule_ < layout.modules.size())
    {
        const auto& module = layout.modules[*selectedModule_];
        box(module.cell, module.cell + module.size() - 1, accent, 2.2f);
    }
    if (placement3d_)
        for (const auto& module : {std::optional{placement3d_->module}, placement3d_->mirror})
            if (module) box(module->cell, module->cell + module->size() - 1, placement3d_->blocked ? danger : placement3d_->replaces ? caution : accent);

    if (!overlay_ || !report_) return;
    const auto& data = *report_;
    // Lift on each strip at the preview angle of attack, and where the total acts.
    const float alpha = glm::radians(previewAlpha_);
    const float speed = AircraftReport::referenceSpeed;
    std::vector<WingLiftSample> lift;
    const std::vector<float> neutral(data.model.controls.size());
    aerodynamicLoads(data.model, data.model.centerOfMass, {0, -std::sin(alpha) * speed, -std::cos(alpha) * speed}, glm::vec3{0},
                     1.225f, neutral, &lift);
    for (const auto& sample : lift) arrow(sample.point, sample.force, glm::vec4{0.48f, 0.92f, 0.91f, 0.85f}, 1.0f / 1500.0f);
    for (std::size_t i = 0; i < data.propellers.size(); ++i)
    {
        const auto& propeller = data.propellers[i];
        arrow(propeller.mount, propeller.direction * propeller.staticThrust, thrustColor, 1.0f / 1500.0f);
        marker(propeller.mount, format("T%zu", i + 1), thrustColor, 4);
    }
    for (std::size_t i = 0; i < data.controls.size(); ++i)
    {
        const auto& control = data.controls[i];
        if (!control.voxels) continue;
        const bool chosen = selectedControl_ == i;
        const auto color = chosen ? hingeColor : glm::vec4{hingeColor.r, hingeColor.g, hingeColor.b, 0.55f};
        line(control.hingePoint - control.hingeAxis * 0.7f, control.hingePoint + control.hingeAxis * 0.7f, chosen ? 2.6f : 1.6f, color);
    }
    for (std::size_t i = 0; i < layout.wheels.size(); ++i)
        if (const auto hub = blueprint_->wheelHub(i))
        {
            const glm::vec3 up{0, 1, 0};
            line(*hub + up * LandingGear::probeStartAboveHub, *hub - up * LandingGear::tireRadius, 2, gearColor);
        }
    if (const auto seat = blueprint_->seat()) marker(blueprint_->center(*seat), "PILOT", ink, 4, -34);
    for (const auto center : data.looseCenters) marker(center, "LOOSE", danger, 6);
    if (data.mass > 0) marker(data.centerOfMass, "CG", massColor, 8, -18);
    if (data.neutralPoint) marker(*data.neutralPoint, "NP", neutralColor, 6, 6);
    if (const auto pressure = centerOfPressure(data.model, alpha)) marker(*pressure, "CP", pressureColor, 5, 22);
}

void AircraftEditorScene::drawData(UiCanvas& canvas, glm::vec2 at, float width, float bottom) const
{
    const auto& data = report_ ? *report_ : report();
    float y = at.y;
    const auto row = [&](const std::string& value, glm::vec4 color = ink) {
        canvas.text({at.x, y}, value, 1.0f, color);
        y += 16;
    };
    row(format(data.mass < 100 ? "DRY MASS %.1f KG   %zu VOXELS" : "DRY MASS %.0f KG   %zu VOXELS", data.mass, data.voxels), massColor);
    row(format("CG       X%+.2f Y%+.2f Z%+.2f", data.centerOfMass.x, data.centerOfMass.y, data.centerOfMass.z), massColor);
    y += 4;
    row(format("WING     %.1f M2  SPAN %.1f M", data.wingArea, data.span));
    row(format("ASPECT   %.1f   LOADING %.0f KG/M2", data.aspectRatio, data.wingLoading));
    row(format("STALL    %.0f KM/H", data.stallSpeed * 3.6f), data.stallSpeed * 3.6f > 160 ? caution : ink);
    row(format("POWER    %.0f KW  %zu PROPELLER%s", data.enginePower / 1000, data.propellers.size(), data.propellers.size() == 1 ? "" : "S"),
        data.enginePower > 0 ? thrustColor : muted);
    row(format("THRUST   %.1f KN   T/W %.2f", data.staticThrust / 1000, data.thrustToWeight),
        data.thrustToWeight < 0.2f ? caution : thrustColor);
    row(format("FUEL     %d L   AMMO %d", data.fuelCapacity, data.ammoCapacity), data.fuelCapacity ? ink : caution);
    y += 4;
    if (data.neutralPoint)
    {
        const auto margin = data.staticMargin * 100;
        row(format("NEUTRAL  Z%+.2f  MARGIN %.0f%%", data.neutralPoint->z, margin),
            margin < 0 ? danger : margin > 70 ? caution : neutralColor);
        row(margin < 0 ? "PITCH UNSTABLE: MOVE CG FORWARD" : margin < 5 ? "MARGINAL PITCH STABILITY" : "PITCH STABLE",
            margin < 0 ? danger : margin < 5 ? caution : good);
    }
    else row("NEUTRAL  NO LIFT", muted);
    if (const auto pressure = centerOfPressure(data.model, glm::radians(previewAlpha_)))
        row(format("PRESSURE Z%+.2f AT %+.0f DEG", pressure->z, previewAlpha_), pressureColor);
    if (data.trimCommand)
        row(format("TRIM     %+.0f%% PITCH AT 1.3 VS", *data.trimCommand * 100), std::abs(*data.trimCommand) > 0.9f ? danger : ink);
    y += 4;
    canvas.text({at.x, y}, "AUTHORITY AT 150 KM/H  RAD/S2", 1.0f, muted);
    y += 15;
    for (int axis = 0; axis < 3; ++axis)
    {
        const float value = data.authority[axis];
        canvas.text({at.x, y}, axisWords[static_cast<std::size_t>(axis)], 1.0f, ink);
        const float bar = width - 100;
        canvas.rectangle({at.x + 46, y}, {bar, 9}, inactive);
        const float fill = std::clamp(value / (axis == 1 ? 20.0f : 4.0f), 0.0f, 1.0f);
        canvas.rectangle({at.x + 46, y}, {bar * fill, 9}, value < 0.15f ? danger : value < 0.5f ? caution : good);
        canvas.text({at.x + 52 + bar, y}, format("%.1f", value), 1.0f, muted);
        y += 14;
    }
    y += 6;
    canvas.text({at.x, y}, data.warnings.empty() ? "READY TO FLY" : "CHECKS", 1.1f, data.warnings.empty() ? good : caution);
    y += 17;
    for (const auto& warning : data.warnings)
    {
        if (y > bottom - 14) break;
        const bool advice = warning.starts_with("NO WHEELS") || warning.starts_with("NO ENGINE") || warning.starts_with("NOSE") ||
                            warning.starts_with("NO FUEL");
        canvas.text({at.x, y}, warning, 1.0f, advice ? caution : danger);
        y += 14;
    }
}

void AircraftEditorScene::draw(UiCanvas& canvas, const RenderView& view) const
{
    if (view.width <= 0 || view.height <= 0) return;
    const auto placement = layout({static_cast<float>(view.width), static_cast<float>(view.height)});
    canvas.setSize(placement.size);
    drawOverlay(canvas, view, placement);
    drawGizmos(canvas, placement);
    const auto size = placement.size;

    canvas.rectangle({0, 0}, {size.x, topHeight}, backdrop);
    canvas.rectangle({0, topHeight - 1}, {size.x, 1}, rule);
    canvas.rectangle({0, topHeight}, {leftWidth, size.y - topHeight}, surface);
    canvas.rectangle({leftWidth - 1, topHeight}, {1, size.y - topHeight}, rule);
    canvas.rectangle({size.x - rightWidth, topHeight}, {rightWidth, size.y - topHeight}, surface);
    canvas.rectangle({size.x - rightWidth, topHeight}, {1, size.y - topHeight}, rule);
    canvas.rectangle({leftWidth, size.y - statusHeight}, {size.x - leftWidth - rightWidth, statusHeight}, backdrop);
    canvas.text({16, 17}, "WORKSHOP", 2.1f, ink);

    const std::size_t modal = choosingEngine_ ? modalStart_ : buttons_.size();
    for (std::size_t i = 0; i < modal; ++i) drawButton(canvas, buttons_[i]);
    for (const auto& label : labels_) canvas.text(label.at, label.text, label.scale, label.color);
    for (const auto& [at, color] : marks_) canvas.rectangle(at, {6, 10}, color);
    drawData(canvas, {size.x - rightWidth + 10, dataTop_}, rightWidth - 20, size.y);

    // Status: what is under the cursor, then the current hint.
    std::string info;
    if (hover_)
    {
        const auto value = blueprint_->voxel(hover_->cell);
        const auto group = blueprint_->group(hover_->cell);
        const auto point = blueprint_->center(hover_->cell);
        const auto& layout = blueprint_->layout();
        std::string owner = group && group <= layout.controls.size() ? layout.controls[group - 1].name : "FIXED";
        if (const auto module = blueprint_->moduleAt(hover_->cell)) owner = std::string(layout.modules[*module].info().name);
        info = format("%s  COLOR %d  %s  X%+.2f Y%+.2f Z%+.2f", std::string(voxelInfo(value).name).c_str(), voxelColor(value),
                      owner.c_str(), point.x, point.y, point.z);
    }
    else if (mode_ == Mode::structure)
    {
        const auto& name = blockInfo[static_cast<std::size_t>(block_)].name;
        info = format("BUILDING WITH %s   BRUSH %d %s   MIRROR %s", std::string(name).c_str(), brushRadius_ * 2 + 1,
                      sphereBrush_ ? "SPHERE" : "CUBE", mirror_ ? "ON" : "OFF");
    }
    else info = format("%s MODE   TAB SWITCHES MODES", modeNames[static_cast<std::size_t>(mode_)]);
    if (cutAxis_) info += format("   CUT %s %d", cutNames[static_cast<std::size_t>(*cutAxis_)], cutLayer_);
    if (testing_)
    {
        const int which = static_cast<int>(std::fmod(testTime_, 4.5f) / 1.5f);
        info = std::string("TESTING ") + axisWords[static_cast<std::size_t>(std::clamp(which, 0, 2))];
    }
    canvas.text({leftWidth + 12, size.y - statusHeight + 8}, info, 1.0f, accent);
    canvas.text({leftWidth + 12, size.y - statusHeight + 24}, message_, 1.0f, ink);

    if (choosingEngine_)
    {
        canvas.rectangle({0, 0}, size, {0.0f, 0.02f, 0.03f, 0.72f});
        const auto corner = (size - chooserSize) * 0.5f;
        canvas.rectangle(corner, chooserSize, surface);
        canvas.rectangle(corner, {chooserSize.x, 2}, accent);
        canvas.text(corner + glm::vec2{16, 16}, "CHOOSE AN ENGINE", 1.6f, ink);
        canvas.text(corner + glm::vec2{16, 40}, "THE NEW DESIGN STARTS FROM IT   BUILD AROUND IT", 1.0f, muted);
        for (std::size_t i = modalStart_; i < buttons_.size(); ++i) drawButton(canvas, buttons_[i]);
    }
}
