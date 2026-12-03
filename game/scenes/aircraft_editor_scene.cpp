#include "aircraft_editor_scene.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <glm/ext/matrix_transform.hpp>
#include <glm/gtc/constants.hpp>

#include "flight/airplane_mesh.h"
#include "flight/aircraft_structure.h"
#include "flight/aircraft_weapon.h"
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
    constexpr glm::vec2 designSize{1100, 700};
    constexpr float topHeight = 52.0f;
    constexpr float leftWidth = 206.0f;
    constexpr float rightWidth = 270.0f;
    constexpr float statusHeight = 42.0f;
    constexpr float initialAzimuth = glm::radians(35.0f);
    constexpr float initialElevation = glm::radians(28.0f);
    constexpr float initialDistance = 15.0f;
    constexpr auto blueprintFile = "aircraft.wings";
    constexpr std::size_t undoLimit = 80;
    constexpr float ammoTypeY = 114;
    constexpr float ammoAmountY = 148;
    constexpr float fuelAmountY = 240;

    constexpr glm::vec4 backdrop{0.040f, 0.075f, 0.098f, 1};
    constexpr glm::vec4 surface{0.062f, 0.105f, 0.13f, 1};
    constexpr glm::vec4 inactive{0.102f, 0.165f, 0.19f, 1};
    constexpr glm::vec4 hovered{0.13f, 0.22f, 0.26f, 1};
    constexpr glm::vec4 selected{0.13f, 0.31f, 0.33f, 1};
    constexpr glm::vec4 ink{0.88f, 0.95f, 0.96f, 1};
    constexpr glm::vec4 muted{0.58f, 0.73f, 0.76f, 1};
    constexpr glm::vec4 disabled{0.32f, 0.42f, 0.46f, 1};
    constexpr glm::vec4 accent{0.48f, 0.92f, 0.91f, 1};
    constexpr glm::vec4 rule{0.31f, 0.43f, 0.48f, 1};
    constexpr glm::vec4 good{0.55f, 0.92f, 0.55f, 1};
    constexpr glm::vec4 caution{1.0f, 0.75f, 0.30f, 1};
    constexpr glm::vec4 danger{1.0f, 0.41f, 0.41f, 1};
    constexpr glm::vec4 massColor{1.0f, 0.79f, 0.28f, 1};
    constexpr glm::vec4 neutralColor{0.40f, 0.85f, 1.0f, 1};
    constexpr glm::vec4 pressureColor{0.55f, 1.0f, 0.55f, 1};
    constexpr glm::vec4 thrustColor{1.0f, 0.55f, 0.27f, 1};
    constexpr glm::vec4 gearColor{0.62f, 0.72f, 1.0f, 1};
    constexpr glm::vec4 hingeColor{0.86f, 0.64f, 1.0f, 1};

    constexpr std::array<glm::vec3, static_cast<std::size_t>(BlockType::count)> blockColors{
        glm::vec3{0.55f, 0.60f, 0.66f}, glm::vec3{0.95f, 0.85f, 0.35f}, glm::vec3{0.35f, 0.80f, 0.75f},
        glm::vec3{0.90f, 0.35f, 0.25f}, glm::vec3{0.30f, 0.30f, 0.34f}, glm::vec3{0.55f, 0.80f, 0.98f}};
    constexpr std::array<glm::vec3, 8> groupColors{
        glm::vec3{1.0f, 0.55f, 0.25f}, glm::vec3{0.35f, 0.75f, 1.0f}, glm::vec3{0.95f, 0.40f, 0.80f},
        glm::vec3{0.55f, 0.95f, 0.35f}, glm::vec3{1.0f, 0.85f, 0.25f}, glm::vec3{0.70f, 0.50f, 1.0f},
        glm::vec3{0.25f, 0.95f, 0.85f}, glm::vec3{1.0f, 0.45f, 0.45f}};
    constexpr std::array<const char*, 3> axisLetters{"P", "R", "Y"};
    constexpr std::array<const char*, 3> axisWords{"PITCH", "ROLL", "YAW"};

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
            return result;
        }();
        return palette;
    }

    struct ToolInfo
    {
        AircraftEditorScene::Tool tool;
        int key;
        const char* label;
        const char* shortcut;
        const char* help;
    };

    constexpr std::array<ToolInfo, 10> tools{{
        {AircraftEditorScene::Tool::place, GLFW_KEY_V, "PLACE", "V", "CLICK OR DRAG TO BUILD   RIGHT CLICK ERASES   ALT CLICK PICKS A BLOCK"},
        {AircraftEditorScene::Tool::erase, GLFW_KEY_E, "ERASE", "E", "CLICK OR DRAG TO REMOVE VOXELS"},
        {AircraftEditorScene::Tool::paint, GLFW_KEY_C, "PAINT", "C", "DRAG TO RECOLOR   SHIFT DRAG CHANGES THE BLOCK TYPE"},
        {AircraftEditorScene::Tool::box, GLFW_KEY_B, "BOX", "B", "LEFT CLICK TWO CORNERS TO FILL   RIGHT CLICK TWO VOXELS TO CLEAR"},
        {AircraftEditorScene::Tool::assign, GLFW_KEY_G, "CONTROL", "G", "DRAG OVER VOXELS TO MAKE THEM MOVE WITH THE SELECTED CONTROL   RIGHT DRAG RELEASES"},
        {AircraftEditorScene::Tool::hinge, GLFW_KEY_H, "HINGE", "H", "CLICK TWO VOXELS FOR A MANUAL HINGE   AUTO HINGE IN THE CONTROLS TAB"},
        {AircraftEditorScene::Tool::seat, GLFW_KEY_T, "SEAT", "T", "CLICK A FRAME VOXEL FOR THE PILOT SEAT"},
        {AircraftEditorScene::Tool::engine, GLFW_KEY_N, "ENGINE", "N", "HOVER A FACE TO PREVIEW   CLICK TO MOUNT   J PROP OR JET   R REVERSE"},
        {AircraftEditorScene::Tool::wheel, GLFW_KEY_W, "WHEEL", "W", "CLICK A FACE TO MOUNT A WHEEL   S STEERING   [ ] STRUT LENGTH   RIGHT CLICK REMOVES"},
        {AircraftEditorScene::Tool::rotate, GLFW_KEY_Q, "ROTATE", "Q", "SELECT A PART AND DRAG AN XYZ RING   SHIFT SNAPS   ESC CANCELS"},
    }};

    bool down(const Input& input, int a, int b) { return input.key(a).down || input.key(b).down; }

    glm::vec3 outerPoint(glm::ivec3 cell)
    {
        return AircraftBlueprint::origin + glm::vec3{cell} * AircraftBlueprint::cellSize;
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

    template <class... Values>
    std::string format(const char* pattern, Values... values)
    {
        char text[160];
        std::snprintf(text, sizeof(text), pattern, values...);
        return text;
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
      eraseMaterial_(std::make_shared<Material>(*material_)),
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
    for (const auto color : groupColors)
    {
        auto tinted = std::make_shared<Material>(*material_);
        tinted->tint = color;
        groupMaterials_.push_back(tinted);
    }
    VoxelGrid marker(glm::vec3{-AircraftBlueprint::cellSize / 2}, {1, 1, 1}, AircraftBlueprint::cellSize);
    marker.set({0, 0, 0}, encodeVoxel(BlockType::frame, 5));
    markerMesh_ = AirplaneMesh::uploadVoxels(marker);
    engineMeshes_ = {AirplaneMesh::engine(EngineKind::propeller), AirplaneMesh::engine(EngineKind::jet)};
    rebuildMeshes();
    refreshReport();
    updateCamera();
    addRenderSource([this](RenderQueue& queue) { submitWorkshop(queue); });
    addUiLayer([this](UiCanvas& canvas, const RenderView& view) { draw(canvas, view); });
    message_ = "BUILD WITH TYPED BLOCKS   ADD CONTROLS, ENGINES AND WHEELS   ENTER TO TEST FLY";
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

void AircraftEditorScene::rebuildMeshes()
{
    const std::span<const glm::vec3> palette = view_ == View::blocks ? std::span<const glm::vec3>(blockPalette())
                                              : view_ == View::groups ? std::span<const glm::vec3>(plainPalette())
                                                                      : std::span<const glm::vec3>(AirplaneMesh::voxelColors());
    partMeshes_.assign(blueprint_->partCount(), nullptr);
    partGrids_.clear();
    for (std::size_t i = 0; i < partMeshes_.size(); ++i)
    {
        const auto& grid = partGrids_.emplace_back(blueprint_->part(i));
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

void AircraftEditorScene::selectTool(Tool tool)
{
    tool_ = tool;
    boxStart_.reset();
    hingeStart_.reset();
    stroke_.reset();
    testing_ = false;
    renaming_ = false;
    for (const auto& info : tools)
        if (info.tool == tool) message_ = info.help;
    if (tool == Tool::assign || tool == Tool::hinge)
    {
        panel_ = Panel::controls;
        if (!selectedControl_ && !blueprint_->layout().controls.empty()) selectedControl_ = 0;
        if (!selectedControl_) message_ = "ADD A CONTROL GROUP FIRST   + GROUP OR + L/R PAIR";
    }
    if (tool == Tool::engine)
    {
        selectedEngine_.reset();
        selectedWheel_.reset();
    }
    if (tool == Tool::engine || tool == Tool::wheel || tool == Tool::seat) panel_ = Panel::mounts;
    if (tool == Tool::rotate) report();
}

void AircraftEditorScene::beginEdit()
{
    pending_ = blueprint_->snapshot();
}

void AircraftEditorScene::edited(bool)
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
    beginEdit();
    *blueprint_ = std::move(design);
    selectedControl_.reset();
    selectedEngine_.reset();
    selectedWheel_.reset();
    boxStart_.reset();
    hingeStart_.reset();
    testing_ = false;
    edited(true);
    message_ = std::move(message);
}

void AircraftEditorScene::changeLoadout(const AircraftLoadout& loadout)
{
    if (blueprint_->layout().loadout == loadout) return;
    beginEdit();
    blueprint_->setLoadout(loadout);
    edited();
}

std::optional<glm::ivec3> AircraftEditorScene::mirrored(glm::ivec3 cell) const
{
    const auto point = blueprint_->center(cell);
    const auto mirror = blueprint_->cellAt({-point.x, point.y, point.z});
    if (mirror == cell || !blueprint_->inBounds(mirror)) return std::nullopt;
    return mirror;
}

std::uint8_t AircraftEditorScene::mirrorGroup(std::uint8_t group, bool create)
{
    if (group == 0 || group > blueprint_->layout().controls.size()) return group;
    const auto source = blueprint_->layout().controls[group - 1];
    std::string partner;
    if (source.name.starts_with("L ")) partner = "R " + source.name.substr(2);
    else if (source.name.starts_with("R ")) partner = "L " + source.name.substr(2);
    else return group;
    const auto& controls = blueprint_->layout().controls;
    for (std::size_t i = 0; i < controls.size(); ++i)
        if (controls[i].name == partner) return static_cast<std::uint8_t>(i + 1);
    if (!create) return group;
    const auto added = blueprint_->addControl(partner);
    if (!added) return group;
    auto& control = blueprint_->control(*added);
    control.axes = source.axes;
    control.inverted = source.inverted;
    control.maxDeflection = source.maxDeflection;
    control.rotation = {source.rotation.w, source.rotation.x, -source.rotation.y, -source.rotation.z};
    return static_cast<std::uint8_t>(*added + 1);
}

bool AircraftEditorScene::place(glm::ivec3 cell, std::uint8_t group)
{
    if (!blueprint_->inBounds(cell) || blueprint_->voxel(cell)) return false;
    const auto value = encodeVoxel(block_, color_);
    bool changed = blueprint_->setVoxel(cell, value, group);
    if (mirror_)
        if (const auto mirror = mirrored(cell); mirror && !blueprint_->voxel(*mirror))
            changed |= blueprint_->setVoxel(*mirror, value, mirrorGroup(group, true));
    return changed;
}

bool AircraftEditorScene::erase(glm::ivec3 cell)
{
    bool changed = blueprint_->setVoxel(cell, 0);
    if (mirror_)
        if (const auto mirror = mirrored(cell)) changed |= blueprint_->setVoxel(*mirror, 0);
    return changed;
}

bool AircraftEditorScene::paint(glm::ivec3 cell, bool block)
{
    const auto recolor = [&](glm::ivec3 target) {
        const auto value = blueprint_->voxel(target);
        if (!value) return false;
        const auto next = block ? encodeVoxel(block_, voxelColor(value)) : encodeVoxel(voxelBlock(value), color_);
        return blueprint_->setVoxel(target, next, blueprint_->group(target));
    };
    bool changed = recolor(cell);
    if (mirror_)
        if (const auto mirror = mirrored(cell)) changed |= recolor(*mirror);
    return changed;
}

bool AircraftEditorScene::assign(glm::ivec3 cell, std::uint8_t group)
{
    bool changed = blueprint_->setGroup(cell, group);
    if (mirror_)
        if (const auto mirror = mirrored(cell); mirror && blueprint_->voxel(*mirror))
            changed |= blueprint_->setGroup(*mirror, mirrorGroup(group, true));
    return changed;
}

void AircraftEditorScene::applyBox(glm::ivec3 first, glm::ivec3 last, bool remove)
{
    const auto low = glm::max(glm::min(first, last), glm::ivec3{0});
    const auto high = glm::min(glm::max(first, last), AircraftBlueprint::size - 1);
    const auto extent = high - low + 1;
    if (extent.x * extent.y * extent.z > 60000)
    {
        message_ = "BOX TOO LARGE   AT MOST 60000 CELLS";
        return;
    }
    beginEdit();
    bool changed = false;
    for (int z = low.z; z <= high.z; ++z)
        for (int y = low.y; y <= high.y; ++y)
            for (int x = low.x; x <= high.x; ++x)
                changed |= remove ? erase({x, y, z}) : place({x, y, z}, 0);
    if (changed)
    {
        edited();
        message_ = format(remove ? "CLEARED %d X %d X %d" : "FILLED %d X %d X %d", extent.x, extent.y, extent.z);
    }
    else pending_.reset();
}

void AircraftEditorScene::addControl(bool pair)
{
    const auto& controls = blueprint_->layout().controls;
    if (controls.size() + (pair ? 2 : 1) > AircraftLayout::maxControls)
    {
        message_ = "AT MOST 8 CONTROL GROUPS";
        return;
    }
    beginEdit();
    const auto exists = [&](const std::string& name) {
        return std::ranges::any_of(blueprint_->layout().controls, [&](const ControlGroup& g) { return g.name == name; });
    };
    if (pair)
    {
        std::string base = "AILERON";
        for (int n = 2; exists("L " + base) || exists("R " + base); ++n) base = "AILERON " + std::to_string(n);
        const auto left = blueprint_->addControl("L " + base);
        const auto right = blueprint_->addControl("R " + base);
        for (const auto index : {left, right}) blueprint_->control(*index).axes[1] = true;
        selectedControl_ = left;
    }
    else selectedControl_ = blueprint_->addControl();
    edited(true);
    tool_ = Tool::assign;
    panel_ = Panel::controls;
    message_ = "DRAG OVER VOXELS TO ADD THEM TO " + blueprint_->layout().controls[*selectedControl_].name +
               "   PICK ITS AXES WITH P R Y";
}

void AircraftEditorScene::deleteSelection()
{
    beginEdit();
    bool changed = false;
    if (panel_ == Panel::controls && selectedControl_)
    {
        changed = blueprint_->removeControl(*selectedControl_);
        selectedControl_.reset();
        renaming_ = false;
    }
    else if (selectedEngine_)
    {
        changed = blueprint_->removeEngine(*selectedEngine_);
        selectedEngine_.reset();
    }
    else if (selectedWheel_)
    {
        changed = blueprint_->removeWheel(*selectedWheel_);
        selectedWheel_.reset();
    }
    if (changed)
    {
        edited(true);
        message_ = "DELETED";
    }
    else pending_.reset();
}

void AircraftEditorScene::useTool(const Hover& hover, bool left, bool right, bool shift)
{
    const auto cell = hover.cell;
    const auto& layout = blueprint_->layout();
    const auto finish = [&](bool changed, std::string done, std::string failed) {
        if (changed)
        {
            edited(true);
            message_ = std::move(done);
        }
        else
        {
            pending_.reset();
            if (!failed.empty()) message_ = std::move(failed);
        }
    };
    beginEdit();
    switch (tool_)
    {
    case Tool::rotate:
        pending_.reset();
        return;
    case Tool::seat:
        if (left) finish(blueprint_->setSeat(cell), "PILOT SEAT SET   LOSING IT ENDS THE FLIGHT", "THE SEAT NEEDS A FIXED FRAME VOXEL");
        else pending_.reset();
        return;
    case Tool::engine:
    {
        for (std::size_t i = 0; i < layout.engines.size(); ++i)
            if (layout.engines[i].cell == cell)
            {
                selectedEngine_ = i;
                selectedWheel_.reset();
                if (right)
                {
                    finish(blueprint_->removeEngine(i), "ENGINE REMOVED", "");
                    selectedEngine_.reset();
                }
                else
                {
                    pending_.reset();
                    message_ = "ENGINE SELECTED   J KIND   R REVERSE   DELETE REMOVES";
                }
                return;
            }
        if (!left)
        {
            pending_.reset();
            return;
        }
        const bool full = layout.engines.size() >= AircraftLayout::maxEngines;
        const bool added = blueprint_->addEngine({cell, hover.normal, hover.normal, engineKind_});
        if (added) selectedEngine_ = blueprint_->layout().engines.size() - 1;
        finish(added, "ENGINE ASSEMBLY MOUNTED",
               full ? "AT MOST 4 ENGINES" : "ENGINES MOUNT ON FIXED VOXELS");
        return;
    }
    case Tool::wheel:
    {
        for (std::size_t i = 0; i < layout.wheels.size(); ++i)
            if (layout.wheels[i].cell == cell)
            {
                selectedWheel_ = i;
                selectedEngine_.reset();
                if (right)
                {
                    finish(blueprint_->removeWheel(i), "WHEEL REMOVED", "");
                    selectedWheel_.reset();
                }
                else
                {
                    pending_.reset();
                    message_ = "WHEEL SELECTED   S STEERING   [ ] STRUT   DELETE REMOVES";
                }
                return;
            }
        if (!left)
        {
            pending_.reset();
            return;
        }
        const bool full = layout.wheels.size() >= AircraftLayout::maxWheels;
        const bool added = blueprint_->addWheel({cell, 0.95f, false, true});
        if (added)
        {
            selectedWheel_ = blueprint_->layout().wheels.size() - 1;
            selectedEngine_.reset();
        }
        finish(added, "WHEEL MOUNTED   S STEERING   [ ] STRUT LENGTH",
               full ? "AT MOST 8 WHEELS" : "WHEELS MOUNT ON FIXED VOXELS");
        return;
    }
    case Tool::hinge:
    {
        pending_.reset();
        if (!left) return;
        if (!selectedControl_)
        {
            message_ = "SELECT A CONTROL GROUP FIRST";
            return;
        }
        const auto point = blueprint_->center(cell);
        if (!hingeStart_)
        {
            hingeStart_ = point;
            message_ = "CLICK THE SECOND HINGE POINT";
            return;
        }
        if (glm::distance(*hingeStart_, point) < 0.05f)
        {
            message_ = "PICK TWO DIFFERENT POINTS";
            return;
        }
        beginEdit();
        blueprint_->control(*selectedControl_).hinge = std::array{*hingeStart_, point};
        hingeStart_.reset();
        edited();
        message_ = "MANUAL HINGE SET   AUTO HINGE RESTORES THE FITTED ONE";
        return;
    }
    case Tool::box:
    {
        pending_.reset();
        const auto corner = right ? cell : cell + glm::ivec3(hover.normal);
        if (!boxStart_)
        {
            boxStart_ = corner;
            boxErase_ = right;
            message_ = right ? "RIGHT CLICK THE OPPOSITE CORNER TO CLEAR" : "CLICK THE OPPOSITE CORNER TO FILL";
            return;
        }
        applyBox(*boxStart_, corner, boxErase_);
        boxStart_.reset();
        return;
    }
    case Tool::assign:
    {
        if (!selectedControl_ && left)
        {
            pending_.reset();
            message_ = "ADD OR SELECT A CONTROL GROUP FIRST";
            return;
        }
        stroke_ = Stroke{right};
        if (assign(cell, right ? 0 : static_cast<std::uint8_t>(*selectedControl_ + 1))) edited();
        return;
    }
    case Tool::paint:
        stroke_ = Stroke{false};
        if (paint(cell, shift)) edited();
        return;
    case Tool::place:
    case Tool::erase:
    {
        const bool removing = tool_ == Tool::erase || right;
        const auto normal = glm::ivec3(hover.normal);
        const int axis = normal.x != 0 ? 0 : normal.y != 0 ? 1 : 2;
        const auto target = removing ? cell : cell + normal;
        const auto group = blueprint_->group(cell);
        stroke_ = Stroke{removing, axis, target[axis], group};
        const bool changed = removing ? erase(target) : place(target, group);
        if (changed) edited();
        return;
    }
    }
}

void AircraftEditorScene::buildButtons(const Layout& placement)
{
    buttons_.clear();
    const auto size = placement.size;
    const auto& layout = blueprint_->layout();
    const auto add = [&](Bounds bounds, std::string label, std::function<void()> action) -> Button& {
        buttons_.push_back({bounds, std::move(label), {}, std::move(action)});
        return buttons_.back();
    };

    // File and history.
    float x = size.x - 10;
    const auto top = [&](std::string label, std::string hint, std::function<void()> action) -> Button& {
        const float width = static_cast<float>(label.size()) * 7.0f + 26.0f;
        x -= width;
        auto& button = add({{x, 12}, {width, 28}}, std::move(label), std::move(action));
        button.hint = std::move(hint);
        x -= 6;
        return button;
    };
    top("TEST FLY", "ENTER", [this] {
        if (report().flightReady) requestedFlight_ = true;
        else message_ = report().warnings.empty() ? "THE DESIGN IS NOT READY" : report().warnings.front();
    }).primary = true;
    top("REDO", "", [this] { redo(); }).enabled = !redo_.empty();
    top("UNDO", "", [this] { undo(); }).enabled = !undo_.empty();
    top("SAVE", "", [this] {
        try
        {
            blueprint_->save(blueprintFile);
            message_ = "SAVED AIRCRAFT.WINGS";
        }
        catch (const std::exception&) { message_ = "COULD NOT SAVE AIRCRAFT.WINGS"; }
    });
    top("LOAD", "", [this] {
        try { replaceDesign(AircraftBlueprint::load(blueprintFile), "LOADED AIRCRAFT.WINGS"); }
        catch (const std::exception&) { message_ = "AIRCRAFT.WINGS MISSING OR INVALID"; }
    });
    top("STOCK", "", [this] { replaceDesign(AircraftBlueprint::stock(), "STOCK AIRPLANE LOADED   UNDO TO GO BACK"); });
    top(confirmNew_ ? "CONFIRM NEW" : "NEW", "", [this] {
        if (!confirmNew_)
        {
            confirmNew_ = true;
            message_ = "CLICK CONFIRM NEW TO START A BLANK DESIGN   UNDO CAN BRING IT BACK";
            return;
        }
        confirmNew_ = false;
        // Two seed voxels straddle the centerline so mirrored building stays symmetric.
        auto blank = AircraftBlueprint::blank();
        for (const float x : {-0.05f, 0.05f}) blank.setVoxel(blank.cellAt({x, 0.05f, 0.05f}), encodeVoxel(BlockType::frame, color_));
        replaceDesign(std::move(blank), "BLANK DESIGN   BUILD OUT FROM THE SEED VOXELS");
        selectTool(Tool::place);
        message_ = "BLANK DESIGN   CLICK OR DRAG ON THE SEED TO BUILD   MIRROR KEEPS IT SYMMETRIC";
        frameCamera(initialAzimuth, initialElevation);
        distance_ = 4.0f;
        updateCamera();
    }).active = confirmNew_;

    // Tools.
    constexpr float column = (leftWidth - 24) / 2;
    for (std::size_t i = 0; i <= tools.size(); ++i)
    {
        const Bounds bounds{{10 + static_cast<float>(i % 2) * (column + 4), 76 + static_cast<float>(i / 2) * 31}, {column, 28}};
        if (i == tools.size())
        {
            auto& mirror = add(bounds, "MIRROR", [this] { mirror_ = !mirror_; });
            mirror.icon = Icon::mirror;
            mirror.hint = "M";
            mirror.active = mirror_;
            continue;
        }
        const auto& info = tools[i];
        auto& button = add(bounds, info.label, [this, tool = info.tool] { selectTool(tool); });
        button.icon = static_cast<Icon>(static_cast<int>(Icon::place) + static_cast<int>(i));
        button.hint = info.shortcut;
        button.active = tool_ == info.tool && !testing_;
    }
    // Blocks.
    for (std::size_t i = 0; i < blockInfo.size(); ++i)
    {
        const auto& info = blockInfo[i];
        auto& button = add({{10, 266 + static_cast<float>(i) * 22}, {leftWidth - 20, 20}},
                           format("%-10s %4.0f G", std::string(info.name).c_str(), info.mass * 1000),
                           [this, i] { block_ = static_cast<BlockType>(i); });
        button.hint = std::to_string(i + 1);
        button.swatch = glm::vec4{blockColors[i], 1};
        button.active = static_cast<std::size_t>(block_) == i;
        button.small = true;
    }
    // Paint.
    for (std::uint8_t color = 1; color <= paintColorCount; ++color)
    {
        const auto index = color - 1;
        auto& button = add({{10 + static_cast<float>(index % 6) * 31, 418 + static_cast<float>(index / 6) * 26}, {28, 22}}, "",
                           [this, color] { color_ = color; });
        button.swatch = glm::vec4{AirplaneMesh::paintColors[color], 1};
        button.active = color_ == color;
    }
    // View.
    const std::array<std::pair<const char*, View>, 3> views{{{"PAINT", View::paint}, {"BLOCKS", View::blocks}, {"GROUPS", View::groups}}};
    for (std::size_t i = 0; i < views.size(); ++i)
    {
        auto& button = add({{10 + static_cast<float>(i) * 63, 490}, {59, 24}}, views[i].first, [this, view = views[i].second] {
            view_ = view;
            meshesDirty_ = true;
        });
        button.active = view_ == views[i].second;
        button.small = true;
    }
    auto& overlay = add({{10, 518}, {91, 26}}, "OVERLAY", [this] { overlay_ = !overlay_; });
    overlay.hint = "O";
    overlay.active = overlay_;
    overlay.icon = Icon::overlay;
    auto& test = add({{105, 518}, {91, 26}}, "TEST", [this] {
        testing_ = !testing_;
        testTime_ = 0;
        message_ = testing_ ? "MOVING EACH CONTROL AXIS IN TURN   P TO RESUME BUILDING" : "";
    });
    test.hint = "P";
    test.active = testing_;
    test.icon = Icon::test;
    const std::array<std::tuple<const char*, const char*, float, float>, 3> cameras{{
        {"TOP", "7", glm::pi<float>(), 1.50f}, {"FRONT", "8", 0.0f, 0.04f}, {"SIDE", "9", glm::half_pi<float>(), 0.04f}}};
    for (std::size_t i = 0; i < cameras.size(); ++i)
    {
        const auto& [label, key, azimuth, elevation] = cameras[i];
        auto& button = add({{10 + static_cast<float>(i) * 63, 562}, {59, 24}}, label,
                           [this, azimuth = azimuth, elevation = elevation] { frameCamera(azimuth, elevation); });
        button.hint = key;
        button.small = true;
    }
    auto& symmetry = add({{10, 594}, {leftWidth - 20, 24}}, "COPY LEFT TO RIGHT", [this] {
        beginEdit();
        bool changed = false;
        std::vector<std::tuple<glm::ivec3, std::uint8_t, std::uint8_t>> left;
        blueprint_->forEachVoxel([&](glm::ivec3 cell, std::uint8_t voxel, std::uint8_t group) {
            if (blueprint_->center(cell).x < 0) left.emplace_back(cell, voxel, group);
        });
        std::vector<glm::ivec3> right;
        blueprint_->forEachVoxel([&](glm::ivec3 cell, std::uint8_t, std::uint8_t) {
            if (blueprint_->center(cell).x > 0) right.push_back(cell);
        });
        for (const auto cell : right) changed |= blueprint_->setVoxel(cell, 0);
        for (const auto& [cell, voxel, group] : left)
            if (const auto mirror = mirrored(cell)) changed |= blueprint_->setVoxel(*mirror, voxel, mirrorGroup(group, true));
        if (changed)
        {
            edited(true);
            message_ = "RIGHT SIDE REBUILT FROM THE LEFT";
        }
        else pending_.reset();
    });
    symmetry.small = true;

    // Inspector tabs.
    const float panelX = size.x - rightWidth + 10;
    const float panelWidth = rightWidth - 20;
    constexpr std::array tabs{std::pair{"DATA", Panel::data}, std::pair{"CONTROLS", Panel::controls},
                              std::pair{"MOUNTS", Panel::mounts}, std::pair{"LOADOUT", Panel::loadout}};
    for (std::size_t i = 0; i < tabs.size(); ++i)
    {
        const float width = (panelWidth - 12) / 4;
        auto& tab = add({{panelX + static_cast<float>(i) * (width + 4), 60}, {width, 24}}, tabs[i].first,
                        [this, panel = tabs[i].second] { panel_ = panel; renaming_ = false; });
        tab.active = panel_ == tabs[i].second;
        tab.small = true;
    }
    const float contentY = 94;
    if (panel_ == Panel::data)
    {
        auto& lower = add({{panelX + panelWidth - 52, contentY}, {24, 18}}, "-", [this] { previewAlpha_ = std::max(previewAlpha_ - 1, -10.0f); });
        lower.small = true;
        auto& raise = add({{panelX + panelWidth - 24, contentY}, {24, 18}}, "+", [this] { previewAlpha_ = std::min(previewAlpha_ + 1, 20.0f); });
        raise.small = true;
    }
    else if (panel_ == Panel::controls)
    {
        float y = contentY;
        for (std::size_t i = 0; i < layout.controls.size(); ++i, y += 48)
        {
            const auto& control = layout.controls[i];
            auto& row = add({{panelX, y}, {panelWidth, 44}}, "", [this, i] {
                selectedControl_ = i;
                renaming_ = false;
                if (tool_ != Tool::rotate)
                {
                    if (tool_ != Tool::hinge) tool_ = Tool::assign;
                    message_ = "DRAG OVER VOXELS TO ADD THEM TO " + blueprint_->layout().controls[i].name;
                }
            });
            row.active = selectedControl_ == i;
            for (std::size_t axis = 0; axis < 3; ++axis)
            {
                auto& chip = add({{panelX + 6 + static_cast<float>(axis) * 27, y + 22}, {24, 18}}, axisLetters[axis], [this, i, axis] {
                    beginEdit();
                    auto& group = blueprint_->control(i);
                    group.axes[axis] = !group.axes[axis];
                    edited();
                });
                chip.active = control.axes[axis];
                chip.small = true;
            }
            auto& invert = add({{panelX + 90, y + 22}, {34, 18}}, "INV", [this, i] {
                beginEdit();
                blueprint_->control(i).inverted = !blueprint_->control(i).inverted;
                edited();
            });
            invert.active = control.inverted;
            invert.small = true;
            const auto deflect = [this, i](float step) {
                beginEdit();
                auto& group = blueprint_->control(i);
                group.maxDeflection = std::clamp(group.maxDeflection + glm::radians(step), glm::radians(5.0f), glm::radians(60.0f));
                edited();
            };
            add({{panelX + 130, y + 22}, {20, 18}}, "-", [deflect] { deflect(-5); }).small = true;
            add({{panelX + 194, y + 22}, {20, 18}}, "+", [deflect] { deflect(5); }).small = true;
        }
        y += 4;
        auto& group = add({{panelX, y}, {(panelWidth - 4) / 2, 24}}, "+ GROUP", [this] { addControl(false); });
        group.small = true;
        group.enabled = layout.controls.size() < AircraftLayout::maxControls;
        auto& pair = add({{panelX + (panelWidth + 4) / 2, y}, {(panelWidth - 4) / 2, 24}}, "+ L/R PAIR", [this] { addControl(true); });
        pair.small = true;
        pair.enabled = layout.controls.size() + 2 <= AircraftLayout::maxControls;
        y += 28;
        const float third = (panelWidth - 8) / 3;
        auto& rename = add({{panelX, y}, {third, 24}}, renaming_ ? "DONE" : "RENAME", [this] {
            renaming_ = !renaming_;
            renameRecorded_ = false;
            message_ = renaming_ ? "TYPE A NAME   L AND R PREFIXES PAIR MIRRORED GROUPS   ENTER TO FINISH" : "";
        });
        rename.enabled = selectedControl_.has_value();
        rename.active = renaming_;
        rename.small = true;
        auto& hinge = add({{panelX + third + 4, y}, {third, 24}}, "AUTO HINGE", [this] {
            beginEdit();
            blueprint_->control(*selectedControl_).hinge.reset();
            edited();
            message_ = "HINGE FITTED TO THE EDGE SHARED WITH THE FRAME";
        });
        hinge.enabled = selectedControl_ && *selectedControl_ < layout.controls.size() && layout.controls[*selectedControl_].hinge.has_value();
        hinge.small = true;
        auto& remove = add({{panelX + 2 * (third + 4), y}, {third, 24}}, "DELETE", [this] { deleteSelection(); });
        remove.enabled = selectedControl_.has_value();
        remove.small = true;
    }
    else if (panel_ == Panel::loadout)
    {
        const auto& loadout = layout.loadout;
        constexpr std::array types{AircraftAmmo::light, AircraftAmmo::standard, AircraftAmmo::heavy};
        const float typeWidth = (panelWidth - 8) / 3;
        for (std::size_t i = 0; i < types.size(); ++i)
        {
            const auto type = types[i];
            const auto& preset = aircraftAmmoPresets[static_cast<std::size_t>(type)];
            auto& button = add({{panelX + i * (typeWidth + 4), ammoTypeY}, {typeWidth, 24}}, std::string(preset.label),
                               [this, type] {
                auto selection = blueprint_->layout().loadout;
                selection.ammo = type;
                changeLoadout(selection);
            });
            button.active = type == loadout.ammo;
            button.small = true;
        }

        const auto amount = [&](float y, int current, int maximum, int step, std::optional<int> AircraftLoadout::* field) {
            const float width = (panelWidth - 20) / 6;
            std::size_t index = 0;
            const auto option = [&](std::string label, std::optional<int> value, bool enabled) {
                auto& button = add({{panelX + index++ * (width + 4), y + 20}, {width, 24}}, std::move(label),
                                   [this, field, value] {
                    auto selection = blueprint_->layout().loadout;
                    selection.*field = value;
                    changeLoadout(selection);
                });
                button.small = true;
                button.enabled = enabled;
            };
            option("0", 0, (loadout.*field) != 0);
            option(format("-%d", step), std::max(0, current - step), current > 0);
            option("-1", std::max(0, current - 1), current > 0);
            option("+1", std::min(maximum, current + 1), current < maximum);
            option(format("+%d", step), std::min(maximum, current + step), current < maximum);
            option("MAX", std::nullopt, (loadout.*field).has_value());
        };
        amount(ammoAmountY, loadoutCapacity_.loadedRounds(loadout), loadoutCapacity_.maxRounds(loadout.ammo), 100,
               &AircraftLoadout::rounds);
        amount(fuelAmountY, loadoutCapacity_.loadedFuel(loadout), loadoutCapacity_.fuelLiters, 10, &AircraftLoadout::fuelLiters);
    }
    else
    {
        float y = contentY;
        add({{panelX + panelWidth - 84, y}, {84, 18}}, "SEAT TOOL", [this] { selectTool(Tool::seat); }).small = true;
        y += 46;
        for (std::size_t i = 0; i < layout.engines.size(); ++i, y += 24)
        {
            const auto& engine = layout.engines[i];
            std::string label = format("#%zu %s", i + 1, engine.kind == EngineKind::jet ? "JET" : "PROP");
            if (report_ && i < report_->engines.size())
                label += format(" %.1fKN %.0f%%", report_->engines[i].staticThrust / 1000, report_->engines[i].rating * 100);
            auto& row = add({{panelX, y}, {panelWidth - 110, 22}}, label, [this, i] { selectedEngine_ = i; selectedWheel_.reset(); });
            row.active = selectedEngine_ == i;
            row.small = true;
            add({{panelX + panelWidth - 106, y}, {38, 22}}, "KIND", [this, i] {
                beginEdit();
                auto& mount = blueprint_->engine(i);
                mount.kind = mount.kind == EngineKind::jet ? EngineKind::propeller : EngineKind::jet;
                edited();
            }).small = true;
            add({{panelX + panelWidth - 64, y}, {34, 22}}, "REV", [this, i] {
                beginEdit();
                blueprint_->engine(i).direction = -blueprint_->engine(i).direction;
                edited();
            }).small = true;
            add({{panelX + panelWidth - 26, y}, {26, 22}}, "X", [this, i] {
                beginEdit();
                if (blueprint_->removeEngine(i)) edited(true);
                selectedEngine_.reset();
            }).small = true;
        }
        auto& engine = add({{panelX, y}, {panelWidth, 22}}, format("+ ENGINE   NEW: %s", engineKind_ == EngineKind::jet ? "JET" : "PROP"),
                           [this] { selectTool(Tool::engine); });
        engine.small = true;
        engine.enabled = layout.engines.size() < AircraftLayout::maxEngines;
        y += 46;
        for (std::size_t i = 0; i < layout.wheels.size(); ++i, y += 24)
        {
            const auto& wheel = layout.wheels[i];
            auto& row = add({{panelX, y}, {panelWidth - 172, 22}}, format("#%zu %.2fM", i + 1, wheel.strut),
                            [this, i] { selectedWheel_ = i; selectedEngine_.reset(); });
            row.active = selectedWheel_ == i;
            row.small = true;
            const auto strut = [this, i](float step) {
                beginEdit();
                auto& mount = blueprint_->wheel(i);
                mount.strut = std::clamp(mount.strut + step, 0.3f, 2.0f);
                edited();
            };
            add({{panelX + panelWidth - 168, y}, {20, 22}}, "-", [strut] { strut(-0.05f); }).small = true;
            add({{panelX + panelWidth - 146, y}, {20, 22}}, "+", [strut] { strut(0.05f); }).small = true;
            auto& steer = add({{panelX + panelWidth - 122, y}, {48, 22}}, "STEER", [this, i] {
                beginEdit();
                blueprint_->wheel(i).steerable = !blueprint_->wheel(i).steerable;
                edited();
            });
            steer.active = wheel.steerable;
            steer.small = true;
            auto& brake = add({{panelX + panelWidth - 72, y}, {44, 22}}, "BRAKE", [this, i] {
                beginEdit();
                blueprint_->wheel(i).brakes = !blueprint_->wheel(i).brakes;
                edited();
            });
            brake.active = wheel.brakes;
            brake.small = true;
            add({{panelX + panelWidth - 26, y}, {26, 22}}, "X", [this, i] {
                beginEdit();
                if (blueprint_->removeWheel(i)) edited(true);
                selectedWheel_.reset();
            }).small = true;
        }
        auto& wheel = add({{panelX, y}, {panelWidth, 22}}, "+ WHEEL", [this] { selectTool(Tool::wheel); });
        wheel.small = true;
        wheel.enabled = layout.wheels.size() < AircraftLayout::maxWheels;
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
    const auto pressed = [&](int key) { return input.key(key).pressed; };
    const bool shift = down(input, GLFW_KEY_LEFT_SHIFT, GLFW_KEY_RIGHT_SHIFT);
    const bool control = down(input, GLFW_KEY_LEFT_CONTROL, GLFW_KEY_RIGHT_CONTROL);
    const bool alt = down(input, GLFW_KEY_LEFT_ALT, GLFW_KEY_RIGHT_ALT);
    if (rotationDrag_)
    {
        updateRotation(!left.down, pressed(GLFW_KEY_ESCAPE), shift);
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
        if (pressed(GLFW_KEY_BACKSPACE) && !name.empty()) name.pop_back();
        if (name != before)
        {
            // One undo step per rename.
            if (!renameRecorded_) beginEdit();
            renameRecorded_ = true;
            blueprint_->control(*selectedControl_).name = name;
            edited();
        }
        if (pressed(GLFW_KEY_ENTER) || pressed(GLFW_KEY_ESCAPE)) renaming_ = false;
    }
    else
    {
        renaming_ = false;
        renameRecorded_ = false;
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
        else
        {
            for (const auto& info : tools)
                if (pressed(info.key)) selectTool(info.tool);
            if (pressed(GLFW_KEY_M)) mirror_ = !mirror_;
            if (pressed(GLFW_KEY_X))
            {
                view_ = static_cast<View>((static_cast<int>(view_) + 1) % 3);
                meshesDirty_ = true;
            }
            if (pressed(GLFW_KEY_O)) overlay_ = !overlay_;
            if (pressed(GLFW_KEY_P))
            {
                testing_ = !testing_;
                testTime_ = 0;
                message_ = testing_ ? "MOVING EACH CONTROL AXIS IN TURN   P TO RESUME BUILDING" : "";
            }
            if (pressed(GLFW_KEY_TAB)) panel_ = static_cast<Panel>((static_cast<int>(panel_) + 1) % 3);
            for (std::size_t i = 0; i < blockInfo.size(); ++i)
                if (pressed(GLFW_KEY_1 + static_cast<int>(i))) block_ = static_cast<BlockType>(i);
            if (pressed(GLFW_KEY_7)) frameCamera(glm::pi<float>(), 1.50f);
            if (pressed(GLFW_KEY_8)) frameCamera(0.0f, 0.04f);
            if (pressed(GLFW_KEY_9)) frameCamera(glm::half_pi<float>(), 0.04f);
            if (pressed(GLFW_KEY_HOME)) frameCamera(initialAzimuth, initialElevation);
            if (pressed(GLFW_KEY_J))
            {
                if (selectedEngine_ && *selectedEngine_ < blueprint_->layout().engines.size())
                {
                    beginEdit();
                    auto& engine = blueprint_->engine(*selectedEngine_);
                    engine.kind = engine.kind == EngineKind::jet ? EngineKind::propeller : EngineKind::jet;
                    edited();
                    message_ = engine.kind == EngineKind::jet ? "ENGINE IS A JET" : "ENGINE IS A PROPELLER";
                }
                else
                {
                    engineKind_ = engineKind_ == EngineKind::jet ? EngineKind::propeller : EngineKind::jet;
                    message_ = engineKind_ == EngineKind::jet ? "NEW ENGINES ARE JETS" : "NEW ENGINES ARE PROPELLERS";
                }
            }
            if (pressed(GLFW_KEY_R) && selectedEngine_ && *selectedEngine_ < blueprint_->layout().engines.size())
            {
                beginEdit();
                blueprint_->engine(*selectedEngine_).direction *= -1.0f;
                edited();
                message_ = "THRUST REVERSED";
            }
            const bool wheel = selectedWheel_ && *selectedWheel_ < blueprint_->layout().wheels.size();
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
            if (pressed(GLFW_KEY_DELETE)) deleteSelection();
            if (pressed(GLFW_KEY_ESCAPE))
            {
                boxStart_.reset();
                hingeStart_.reset();
                testing_ = false;
                confirmNew_ = false;
                message_.clear();
            }
            if (pressed(GLFW_KEY_ENTER) || pressed(GLFW_KEY_KP_ENTER))
            {
                if (report().flightReady) requestedFlight_ = true;
                else message_ = report().warnings.empty() ? "THE DESIGN IS NOT READY" : report().warnings.front();
            }
        }
    }
    if (pressed(GLFW_KEY_F6))
    {
        frame.scenes.requestScene(flightSceneId);
        return;
    }

    buildButtons(placement_);
    bool consumed = false;
    if (left.pressed)
    {
        const bool confirming = confirmNew_;
        for (auto button = buttons_.rbegin(); button != buttons_.rend(); ++button)
            if (button->enabled && button->bounds.contains(pointer_))
            {
                const auto action = button->action;
                action();
                consumed = true;
                break;
            }
        // Any other click cancels a pending NEW.
        if (confirming && confirmNew_) confirmNew_ = false;
    }
    if (requestedFlight_)
    {
        frame.scenes.requestScene(aircraftTestFlightSceneId);
        return;
    }

    const bool inView = placement_.viewport.contains(pointer_);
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
    if (!left.down && !right.down) stroke_.reset();
    if (!orbiting_ && !consumed && left.pressed && inView)
    {
        consumed = snapViewAxis(placement_);
        if (!consumed && tool_ == Tool::rotate)
        {
            if (!testing_) rotationDrag_ = pickRotationHandle(placement_);
            if (!testing_ && !rotationDrag_) selectPart(windowSize, cursor);
            consumed = true;
        }
    }
    if (!testing_ && tool_ != Tool::rotate && !orbiting_ && !consumed && inView)
    {
        hover_ = pick(windowSize, cursor);
        if ((left.pressed || right.pressed) && hover_)
        {
            if (alt && left.pressed)
            {
                const auto value = blueprint_->voxel(hover_->cell);
                block_ = voxelBlock(value);
                color_ = voxelColor(value);
                if (const auto group = blueprint_->group(hover_->cell)) selectedControl_ = group - 1u;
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
                    const bool changed = stroke_->erase ? erase(*cell) : place(*cell, stroke_->group);
                    if (changed) edited();
                }
            }
            else if (hover_ && tool_ == Tool::paint && paint(hover_->cell, shift)) edited();
            else if (hover_ && tool_ == Tool::assign && selectedControl_ &&
                     assign(hover_->cell, stroke_->erase ? 0 : static_cast<std::uint8_t>(*selectedControl_ + 1))) edited();
        }
        if (hover_ && !stroke_ && (tool_ == Tool::place || tool_ == Tool::erase))
        {
            const bool removing = tool_ == Tool::erase || right.down;
            const auto target = removing ? hover_->cell : hover_->cell + glm::ivec3(hover_->normal);
            if (blueprint_->inBounds(target) && (removing || !blueprint_->voxel(target)))
            {
                const auto group = blueprint_->group(hover_->cell);
                preview_.emplace_back(target, group);
                if (mirror_)
                    if (const auto mirror = mirrored(target))
                        preview_.emplace_back(*mirror, removing ? blueprint_->group(*mirror) : mirrorGroup(group, false));
            }
            previewErase_ = removing;
        }
    }
    if (!left.down && !right.down) pending_.reset();

    if (selectedControl_ && *selectedControl_ >= blueprint_->layout().controls.size()) selectedControl_.reset();
    if (selectedEngine_ && *selectedEngine_ >= blueprint_->layout().engines.size()) selectedEngine_.reset();
    if (selectedWheel_ && *selectedWheel_ >= blueprint_->layout().wheels.size()) selectedWheel_.reset();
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
        else if ((tool_ == Tool::assign || tool_ == Tool::hinge || (tool_ == Tool::rotate && panel_ == Panel::controls)) &&
                 selectedControl_ && part == *selectedControl_ + 1)
            material = addMaterial_.get();
        queue.push_back({*partMeshes_[part], *material, transform, false});
    }

    const auto& layout = blueprint_->layout();
    const auto submitEngine = [&](const EngineMount& engine, const Material& material) {
        const auto pose = AirplaneMesh::engineTransform(blueprint_->mountPosition(engine.cell), engine);
        queue.push_back({*engineMeshes_[engine.kind == EngineKind::jet ? 1 : 0], material,
                         glm::translate(glm::mat4{1}, pose.position) * glm::mat4_cast(pose.rotation), false});
    };
    for (std::size_t i = 0; i < layout.engines.size(); ++i)
    {
        auto engine = layout.engines[i];
        engine.rotation = previewRotation({PartKind::engine, i}, engine.rotation);
        submitEngine(engine, selectedEngine_ == i ? *addMaterial_ : *material_);
    }
    for (std::size_t i = 0; i < layout.wheels.size(); ++i)
        if (blueprint_->wheelHub(i))
        {
            const auto& mount = layout.wheels[i];
            const auto rotation = previewRotation({PartKind::wheel, i}, mount.rotation);
            const auto hub = blueprint_->mountPosition(mount.cell) + rotation * glm::vec3{0, -mount.strut, 0};
            const auto& material = selectedWheel_ == i ? *addMaterial_ : *material_;
            queue.push_back({wheelMesh(mount.strut), material, glm::translate(glm::mat4{1}, hub) * glm::mat4_cast(rotation), false});
        }
    if (tool_ == Tool::engine && hover_ && blueprint_->mountable(hover_->cell) &&
        layout.engines.size() < AircraftLayout::maxEngines &&
        std::ranges::none_of(layout.engines, [&](const auto& engine) { return engine.cell == hover_->cell; }))
        submitEngine({hover_->cell, hover_->normal, hover_->normal, engineKind_}, *addMaterial_);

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
    if (hingeStart_) marker(*hingeStart_, *addMaterial_, 1.3f);
    if (hover_ && (tool_ == Tool::seat || tool_ == Tool::wheel || tool_ == Tool::hinge))
        marker(blueprint_->center(hover_->cell) + hover_->normal * 0.06f, *addMaterial_, 1.1f);
}

void AircraftEditorScene::drawButton(UiCanvas& canvas, const Button& button) const
{
    const auto p = button.bounds.position;
    const auto size = button.bounds.size;
    const bool over = button.enabled && button.bounds.contains(pointer_);
    glm::vec4 fill = button.active ? selected : over ? hovered : inactive;
    if (button.primary) fill = over ? glm::vec4{0.62f, 1.0f, 0.98f, 1} : accent;
    canvas.rectangle(p, size, fill);
    if (button.active && !button.primary) canvas.rectangle(p + glm::vec2{0, size.y - 2}, {size.x, 2}, accent);
    const auto color = button.primary ? glm::vec4{0.04f, 0.10f, 0.12f, 1} : !button.enabled ? disabled : button.active ? accent : ink;
    float textX = p.x + 7;
    if (button.swatch.a > 0)
    {
        if (button.label.empty())
        {
            canvas.rectangle(p + glm::vec2{3}, size - glm::vec2{6}, button.swatch);
            return;
        }
        canvas.rectangle(p + glm::vec2{4, 4}, {12, size.y - 8}, button.swatch);
        textX += 14;
    }
    if (button.icon != Icon::none)
    {
        const auto at = p + glm::vec2{6, (size.y - 14) * 0.5f};
        const auto line = [&](glm::vec2 a, glm::vec2 b) { canvas.line(at + a, at + b, 1.4f, color); };
        const auto circle = [&](glm::vec2 c, float r) { canvas.circle(at + c, r, 1.4f, color, 12); };
        const auto rect = [&](glm::vec2 a, glm::vec2 b) {
            line(a, {b.x, a.y}); line({b.x, a.y}, b); line(b, {a.x, b.y}); line({a.x, b.y}, a);
        };
        switch (button.icon)
        {
        case Icon::place: rect({1, 1}, {13, 13}); line({4, 7}, {10, 7}); line({7, 4}, {7, 10}); break;
        case Icon::erase: line({1, 9}, {8, 2}); line({8, 2}, {13, 7}); line({13, 7}, {7, 13}); line({7, 13}, {1, 9}); break;
        case Icon::paint: rect({2, 1}, {12, 6}); line({12, 3.5f}, {14, 3.5f}); line({14, 3.5f}, {14, 8}); line({14, 8}, {7, 8}); line({7, 8}, {7, 13}); break;
        case Icon::box: rect({1, 4}, {10, 13}); line({1, 4}, {4, 1}); line({10, 4}, {13, 1}); line({4, 1}, {13, 1}); line({13, 1}, {13, 10}); line({10, 13}, {13, 10}); break;
        case Icon::assign: line({1, 10}, {9, 10}); line({9, 10}, {13, 5}); circle({9, 10}, 1.5f); break;
        case Icon::hinge: circle({7, 7}, 2); line({1, 4}, {4, 6}); line({1, 10}, {4, 8}); line({10, 6}, {13, 4}); line({10, 8}, {13, 10}); break;
        case Icon::seat: circle({5, 2.5f}, 1.6f); line({3, 5}, {4, 11}); line({4, 11}, {12, 11}); line({7, 6}, {8, 8}); line({8, 8}, {12, 8}); break;
        case Icon::engine: circle({7, 7}, 2.2f); line({1, 2}, {13, 12}); line({13, 2}, {1, 12}); break;
        case Icon::wheel: circle({7, 8}, 5); circle({7, 8}, 1.4f); break;
        case Icon::rotate: circle({7, 7}, 5); line({11, 1}, {12, 6}); line({12, 6}, {7, 5}); break;
        case Icon::mirror: line({7, 1}, {7, 13}); line({5, 3}, {1, 10}); line({1, 10}, {5, 10}); line({9, 3}, {13, 10}); line({13, 10}, {9, 10}); break;
        case Icon::overlay: circle({7, 7}, 5); line({7, 1}, {7, 13}); line({1, 7}, {13, 7}); break;
        case Icon::test: line({1, 3}, {13, 3}); line({1, 10}, {13, 10}); line({5, 1}, {5, 5}); line({9, 8}, {9, 12}); break;
        default: break;
        }
        textX += 16;
    }
    const float textScale = button.small ? 1.0f : 1.1f;
    const auto textSize = canvas.measureText(button.label, textScale);
    const bool centered = button.icon == Icon::none && button.swatch.a == 0;
    const glm::vec2 textAt{centered ? p.x + (size.x - textSize.x) * 0.5f : textX, p.y + (size.y - textSize.y) * 0.5f};
    canvas.text(textAt, button.label, textScale, color);
    if (!button.hint.empty() && !button.primary)
    {
        const auto hintSize = canvas.measureText(button.hint, 0.9f);
        const glm::vec2 badge{p.x + size.x - hintSize.x - 6, p.y + (size.y - hintSize.y) * 0.5f};
        canvas.text(badge, button.hint, 0.9f, button.enabled ? muted : disabled);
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

    if (boxStart_ && hover_)
    {
        const auto corner = boxErase_ ? hover_->cell : hover_->cell + glm::ivec3(hover_->normal);
        const auto low = outerPoint(glm::min(*boxStart_, corner));
        const auto high = outerPoint(glm::max(*boxStart_, corner) + 1);
        const auto color = boxErase_ ? danger : accent;
        for (int a = 0; a < 3; ++a)
            for (int b = 0; b < 4; ++b)
            {
                glm::vec3 from = low, to = low;
                const int u = (a + 1) % 3, v = (a + 2) % 3;
                from[u] = to[u] = (b & 1) ? high[u] : low[u];
                from[v] = to[v] = (b & 2) ? high[v] : low[v];
                to[a] = high[a];
                line(from, to, 1.5f, color);
            }
    }

    if (!overlay_ || !report_) return;
    const auto& data = *report_;
    const auto& layout = blueprint_->layout();
    // Lift on each strip at the preview angle of attack, and where the total acts.
    const float alpha = glm::radians(previewAlpha_);
    const float speed = AircraftReport::referenceSpeed;
    std::vector<WingLiftSample> lift;
    const std::vector<float> neutral(data.model.controls.size());
    aerodynamicLoads(data.model, data.model.centerOfMass, {0, -std::sin(alpha) * speed, -std::cos(alpha) * speed}, glm::vec3{0},
                     1.225f, neutral, &lift);
    for (const auto& sample : lift) arrow(sample.point, sample.force, glm::vec4{0.48f, 0.92f, 0.91f, 0.85f}, 1.0f / 1500.0f);
    for (std::size_t i = 0; i < data.engines.size(); ++i)
    {
        const auto& engine = data.engines[i];
        arrow(engine.mount, engine.direction * engine.staticThrust, thrustColor, 1.0f / 1500.0f);
        marker(engine.mount, format("T%zu", i + 1), thrustColor, 4);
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
    if (layout.seat) marker(blueprint_->center(*layout.seat), "SEAT", ink, 4, -34);
    for (const auto center : data.looseCenters) marker(center, "LOOSE", danger, 6);
    if (data.mass > 0) marker(data.centerOfMass, "CG", massColor, 8, -18);
    if (data.neutralPoint) marker(*data.neutralPoint, "NP", neutralColor, 6, 6);
    if (const auto pressure = centerOfPressure(data.model, alpha)) marker(*pressure, "CP", pressureColor, 5, 22);
}

void AircraftEditorScene::drawPanel(UiCanvas& canvas, const Layout& placement) const
{
    const auto size = placement.size;
    const float panelX = size.x - rightWidth + 10;
    const float panelWidth = rightWidth - 20;
    const auto& data = report_ ? *report_ : report();
    const auto& layout = blueprint_->layout();
    const auto text = [&](glm::vec2 at, const std::string& value, glm::vec4 color, float scale = 1.05f) {
        canvas.text(at, value, scale, color);
    };
    const auto heading = [&](glm::vec2 at, std::string_view value) { canvas.text(at, value, 1.0f, muted); };

    heading({10, 62}, "TOOLS");
    heading({10, 252}, "BLOCKS   MASS PER VOXEL");
    heading({10, 404}, "PAINT");
    heading({10, 476}, "VIEW");
    heading({10, 550}, "CAMERA");

    const float contentY = 94;
    if (panel_ == Panel::data)
    {
        float y = contentY + 4;
        text({panelX, y}, format("PREVIEW AOA %+.0f DEG", previewAlpha_), ink);
        y += 26;
        const auto row = [&](const std::string& value, glm::vec4 color = ink) {
            text({panelX, y}, value, color);
            y += 17;
        };
        row(format(data.mass < 100 ? "DRY MASS %.1f KG   %zu VOXELS" : "DRY MASS %.0f KG   %zu VOXELS", data.mass, data.voxels), massColor);
        row(format("CG       X%+.2f Y%+.2f Z%+.2f", data.centerOfMass.x, data.centerOfMass.y, data.centerOfMass.z), massColor);
        row(format("INERTIA  P%.0f Y%.0f R%.0f", data.inertia[0][0], data.inertia[1][1], data.inertia[2][2]), muted);
        y += 6;
        row(format("WING     %.1f M2  SPAN %.1f M", data.wingArea, data.span));
        row(format("ASPECT   %.1f   LOADING %.0f KG/M2", data.aspectRatio, data.wingLoading));
        row(format("STALL    %.0f KM/H", data.stallSpeed * 3.6f), data.stallSpeed * 3.6f > 160 ? caution : ink);
        row(format("THRUST   %.1f KN   T/W %.2f", data.staticThrust / 1000, data.thrustToWeight),
            data.thrustToWeight < 0.2f ? caution : thrustColor);
        y += 6;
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
        y += 6;
        text({panelX, y}, "AUTHORITY AT 150 KM/H  RAD/S2", muted, 1.0f);
        y += 16;
        for (int axis = 0; axis < 3; ++axis)
        {
            const float value = data.authority[axis];
            text({panelX, y}, axisWords[static_cast<std::size_t>(axis)], ink, 1.0f);
            const float width = panelWidth - 100;
            canvas.rectangle({panelX + 46, y}, {width, 9}, inactive);
            const float fill = std::clamp(value / (axis == 1 ? 20.0f : 4.0f), 0.0f, 1.0f);
            canvas.rectangle({panelX + 46, y}, {width * fill, 9}, value < 0.15f ? danger : value < 0.5f ? caution : good);
            text({panelX + 52 + width, y}, format("%.1f", value), muted, 1.0f);
            y += 15;
        }
        y += 8;
        text({panelX, y}, data.warnings.empty() ? "READY TO FLY" : "CHECKS", data.warnings.empty() ? good : caution, 1.1f);
        y += 18;
        for (const auto& warning : data.warnings)
        {
            if (y > size.y - 20) break;
            const bool advice = warning.starts_with("NO WHEELS") || warning.starts_with("NO ENGINE") || warning.starts_with("NOSE");
            text({panelX, y}, warning, advice ? caution : danger, 0.95f);
            y += 14;
        }
    }
    else if (panel_ == Panel::controls)
    {
        float y = contentY;
        if (layout.controls.empty())
        {
            text({panelX, y + 74}, "NO CONTROL GROUPS YET", muted);
            text({panelX, y + 92}, "+ L/R PAIR MAKES MIRRORED AILERONS", muted, 0.95f);
            text({panelX, y + 108}, "+ GROUP MAKES AN ELEVATOR OR RUDDER", muted, 0.95f);
        }
        for (std::size_t i = 0; i < layout.controls.size(); ++i, y += 48)
        {
            const auto& group = layout.controls[i];
            const auto swatch = groupColors[i % groupColors.size()];
            canvas.rectangle({panelX + 3, y + 5}, {6, 10}, glm::vec4{swatch, 1});
            auto name = group.name;
            if (renaming_ && selectedControl_ == i) name += "_";
            text({panelX + 14, y + 5}, name, selectedControl_ == i ? accent : ink);
            text({panelX + 154, y + 26}, format("%2.0f", glm::degrees(group.maxDeflection)), ink, 1.0f);
            text({panelX + 220, y + 27}, group.hinge ? "MAN" : "AUTO", muted, 0.9f);
            if (i >= data.controls.size()) continue;
            const auto& control = data.controls[i];
            std::string status = format("%zu VOX", control.voxels);
            glm::vec4 color = good;
            const float strongest = std::max({std::abs(control.effect.x), std::abs(control.effect.y), std::abs(control.effect.z)});
            if (!control.voxels) { status = "EMPTY"; color = caution; }
            else if (!control.attached) { status = "LOOSE"; color = danger; }
            else if (!group.axes[0] && !group.axes[1] && !group.axes[2]) { status = "NO AXIS"; color = caution; }
            else
                for (std::size_t axis = 0; axis < 3; ++axis)
                    if (group.axes[axis] && std::abs(control.effect[static_cast<int>(axis)]) < std::max(30.0f, 0.15f * strongest))
                    {
                        status = std::string("WEAK ") + axisLetters[axis];
                        color = caution;
                    }
            const auto statusSize = canvas.measureText(status, 1.0f);
            text({panelX + panelWidth - statusSize.x - 6, y + 5}, status, color, 1.0f);
        }
    }
    else if (panel_ == Panel::loadout)
    {
        const auto& loadout = layout.loadout;
        heading({panelX, contentY + 4}, "AMMUNITION");
        text({panelX, ammoAmountY}, format("%d / %d ROUNDS", loadoutCapacity_.loadedRounds(loadout),
                                         loadoutCapacity_.maxRounds(loadout.ammo)), ink);
        text({panelX, ammoAmountY + 50}, "FIXED FRAME BLOCKS SET AMMO SPACE", muted, 0.9f);
        heading({panelX, fuelAmountY - 18}, "FUEL");
        text({panelX, fuelAmountY}, format("%d / %d LITERS", loadoutCapacity_.loadedFuel(loadout), loadoutCapacity_.fuelLiters), ink);
        text({panelX, fuelAmountY + 50}, "FRAME AND FIXED WINGS SET TANK SIZE", muted, 0.9f);
    }
    else
    {
        float y = contentY;
        text({panelX, y + 4}, layout.seat ? "SEAT     MOUNTED" : "SEAT     NONE", layout.seat ? ink : caution);
        y += 30;
        text({panelX, y}, "ENGINES", muted, 1.0f);
        y = contentY + 46 + static_cast<float>(layout.engines.size()) * 24 + 32;
        text({panelX, y}, "WHEELS   STRUT", muted, 1.0f);
        text({panelX, size.y - 60}, "ENGINE BLOCKS WITHIN 1.5 M OF", muted, 0.9f);
        text({panelX, size.y - 46}, "A MOUNT SET ITS POWER", muted, 0.9f);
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
    canvas.text({16, 17}, "AIRCRAFT WORKSHOP", 2.1f, ink);

    for (const auto& button : buttons_) drawButton(canvas, button);
    drawPanel(canvas, placement);

    // Status: what is under the cursor, then the current hint.
    std::string info;
    if (hover_)
    {
        const auto value = blueprint_->voxel(hover_->cell);
        const auto group = blueprint_->group(hover_->cell);
        const auto point = blueprint_->center(hover_->cell);
        const auto& controls = blueprint_->layout().controls;
        info = format("%s  COLOR %d  %s  X%+.2f Y%+.2f Z%+.2f", std::string(voxelInfo(value).name).c_str(), voxelColor(value),
                      group && group <= controls.size() ? controls[group - 1].name.c_str() : "FIXED", point.x, point.y, point.z);
    }
    else
    {
        const auto& name = blockInfo[static_cast<std::size_t>(block_)].name;
        info = format("BUILDING WITH %s   MIRROR %s", std::string(name).c_str(), mirror_ ? "ON" : "OFF");
    }
    if (testing_)
    {
        const int which = static_cast<int>(std::fmod(testTime_, 4.5f) / 1.5f);
        info = std::string("TESTING ") + axisWords[static_cast<std::size_t>(std::clamp(which, 0, 2))];
    }
    canvas.text({leftWidth + 12, size.y - statusHeight + 8}, info, 1.0f, accent);
    canvas.text({leftWidth + 12, size.y - statusHeight + 24}, message_, 1.0f, ink);
}
