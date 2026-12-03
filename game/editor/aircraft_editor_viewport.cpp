#include "aircraft_workshop.h"

#include <algorithm>
#include <cmath>

#include <glm/ext/matrix_transform.hpp>
#include <glm/gtc/constants.hpp>

#include "aircraft_editor_style.h"
#include "flight/aircraft_structure.h"
#include "flight/airplane_mesh.h"
#include "flight/aircraft_bomb.h"
#include "flight/landing_gear.h"
#include "rendering/material.h"
#include "rendering/perspective_camera.h"
#include "rendering/render_view.h"
#include "rendering/vertex_buffer_layout.h"
#include "ui/ui_canvas.h"
#include "world/world_assets.h"

using namespace workshop;

namespace
{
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

void AircraftWorkshop::initializeViewport()
{
    platformGrid_ = buildPlatformGrid();
    material_ = createVertexColorMaterial();
    fixedMaterial_ = std::make_shared<Material>(*material_);
    addMaterial_ = std::make_shared<Material>(*material_);
    eraseMaterial_ = std::make_shared<Material>(*material_);
    replaceMaterial_ = std::make_shared<Material>(*material_);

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
    std::array<glm::vec3, 256> previewPalette;
    previewPalette.fill(AirplaneMesh::paintColors[5]);
    for (std::size_t model = 0; model < moduleModels.size(); ++model)
    {
        if (!moduleModels[model].engineShape) continue;
        for (std::uint8_t orientation = 0; orientation < 3; ++orientation)
        {
            const ModuleMount module{static_cast<std::uint8_t>(model), glm::ivec3{0}, orientation};
            VoxelGrid grid(glm::vec3{0}, module.size(), AircraftBlueprint::cellSize);
            module.forEachVoxel([&](glm::ivec3 cell, std::uint8_t value) { grid.set(cell, value); });
            modulePreviews_[model][orientation] = AirplaneMesh::uploadVoxels(grid, {}, previewPalette);
        }
    }
    propellerMesh_ = AirplaneMesh::propeller();
    pylonMesh_ = AirplaneMesh::pylon();
    for (std::size_t i = 1; i < bombMeshes_.size(); ++i)
        bombMeshes_[i] = AirplaneMesh::bomb(static_cast<BombType>(i));
    cutLayer_ = AircraftBlueprint::size.x / 2 - 1;
    rebuildMeshes();
}

bool AircraftWorkshop::hidden(glm::ivec3 cell) const
{
    return cutAxis_ && cell[*cutAxis_] > cutLayer_;
}

void AircraftWorkshop::rebuildMeshes()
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

const Mesh& AircraftWorkshop::wheelMesh(float strut) const
{
    const int key = static_cast<int>(std::lround(strut * 100.0f));
    auto& mesh = wheelMeshes_[key];
    if (!mesh) mesh = AirplaneMesh::landingGear(strut);
    return *mesh;
}

void AircraftWorkshop::updateCamera()
{
    const float horizontal = distance_ * std::cos(elevation_);
    camera_.lookAt(focus_ + glm::vec3{horizontal * std::sin(azimuth_), distance_ * std::sin(elevation_),
                                      -horizontal * std::cos(azimuth_)}, focus_);
}

void AircraftWorkshop::frameCamera(float azimuth, float elevation)
{
    azimuth_ = azimuth;
    elevation_ = elevation;
    distance_ = initialDistance;
    focus_ = glm::vec3{0, 0, -0.3f};
    updateCamera();
}

glm::vec3 AircraftWorkshop::rayEnd(glm::vec2 windowSize, glm::vec2 cursor) const
{
    const auto normalized = glm::vec2{2, -2} * cursor / windowSize + glm::vec2{-1, 1};
    const auto inverse = glm::inverse(camera_.projection(windowSize.x / windowSize.y) * camera_.view());
    const auto farPoint = inverse * glm::vec4{normalized, 1, 1};
    return glm::vec3(farPoint) / farPoint.w;
}

std::optional<AircraftWorkshop::Hover> AircraftWorkshop::pick(glm::vec2 windowSize, glm::vec2 cursor) const
{
    const auto hit = traceVoxels(camera_.position(), rayEnd(windowSize, cursor));
    if (!hit) return std::nullopt;
    return Hover{hit->cell, hit->normal};
}

std::optional<glm::ivec3> AircraftWorkshop::planeCell(glm::vec2 windowSize, glm::vec2 cursor, const Stroke& stroke) const
{
    auto origin = camera_.position();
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

void AircraftWorkshop::submitWorkshop(RenderQueue& queue) const
{
    if (camera_.position().y > -1.75f) queue.push_back({*platformGrid_, *material_, glm::mat4{1}, false});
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
    const auto submitPylon = [&](const PylonMount& pylon, const Material& material) {
        const auto mount = blueprint_->center(pylon.cell);
        queue.push_back({*pylonMesh_, material, glm::translate(glm::mat4{1}, mount), false});
        if (const auto& mesh = bombMeshes_[static_cast<std::size_t>(pylon.bomb)])
            queue.push_back({*mesh, material, glm::translate(glm::mat4{1}, mount + bombOffset), false});
    };
    for (const auto& pylon : layout.pylons)
        if (!hidden(pylon.cell))
            submitPylon(pylon, tool_ == Tool::pylon && hover_ && hover_->cell == pylon.cell ? *addMaterial_ : *material_);
    if (tool_ == Tool::pylon && hover_ && hover_->normal.y < -0.5f && blueprint_->canAddPylon(hover_->cell))
    {
        submitPylon({hover_->cell}, *addMaterial_);
        if (mirror_ && layout.pylons.size() + 1 < AircraftLayout::maxPylons)
            if (const auto twin = mirrored(hover_->cell); twin && !hidden(*twin) && blueprint_->canAddPylon(*twin))
                submitPylon({*twin}, *addMaterial_);
    }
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
                const auto half = size * (AircraftBlueprint::cellSize * 0.5f);
                const auto center = outerPoint(module->cell) + half;
                const auto& preview = modulePreviews_[module->model][module->orientation];
                if (preview && !module->solidEngine)
                {
                    const auto transform = glm::translate(glm::mat4{1}, center - 1.01f * half);
                    queue.push_back({*preview, material, glm::scale(transform, glm::vec3{1.01f}), false});
                    continue;
                }
                queue.push_back({*markerMesh_, material, glm::scale(glm::translate(glm::mat4{1}, center), size * 0.98f), false});
            }
    }
}

void AircraftWorkshop::drawOverlay(UiCanvas& canvas, const RenderView& view, const Layout& placement) const
{
    const auto viewProjection = view.viewProjection();
    const auto project = [&](glm::vec3 point) -> std::optional<glm::vec2> {
        const auto clip = viewProjection * glm::vec4{point, 1.0f};
        if (clip.w <= 0.03f || std::abs(clip.z) > clip.w) return std::nullopt;
        return placement.size * (glm::vec2{0.5f} + glm::vec2{0.5f, -0.5f} * glm::vec2(clip) / clip.w);
    };
    if (mode_ == Mode::loadout)
    {
        const auto& pylons = blueprint_->layout().pylons;
        for (std::size_t i = 0; i < pylons.size(); ++i)
            if (!hidden(pylons[i].cell))
                if (const auto point = project(blueprint_->center(pylons[i].cell) + bombOffset); point && placement.viewport.contains(*point))
                {
                    canvas.circle(*point, 9.0f, 1.5f, caution);
                    canvas.text(*point - glm::vec2{2.5f, 4.0f}, format("%zu", i + 1), 1.0f, ink);
                }
    }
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
