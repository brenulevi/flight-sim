#include "aircraft_editor_scene.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <glm/gtc/constants.hpp>

#include "flight/aircraft_structure.h"
#include "flight/airplane_mesh.h"
#include "flight/landing_gear.h"
#include "ui/ui_canvas.h"

namespace
{
    constexpr std::array axes{glm::vec3{1, 0, 0}, glm::vec3{0, 1, 0}, glm::vec3{0, 0, 1}};
    constexpr std::array colors{glm::vec4{1.0f, 0.36f, 0.32f, 1}, glm::vec4{0.46f, 0.94f, 0.46f, 1},
                                glm::vec4{0.40f, 0.72f, 1.0f, 1}};
    constexpr std::array labels{"X", "Y", "Z"};
    constexpr glm::vec2 viewGizmoOffset{57, 62};
    constexpr float ringRadius = 66.0f;

    glm::vec2 screenPoint(glm::vec4 clip, glm::vec2 size)
    {
        return size * (glm::vec2{0.5f} + glm::vec2{0.5f, -0.5f} * glm::vec2(clip) / clip.w);
    }
}

// Traces the voxels as shown: the section cut hides cells, and surfaces sit at their neutral angle.
std::optional<VoxelHit> AircraftEditorScene::traceVoxels(glm::vec3 start, glm::vec3 end) const
{
    const auto& controls = blueprint_->layout().controls;
    const bool rotated = std::ranges::any_of(controls, [](const auto& control) { return control.rotation != neutralPartRotation; });
    if (partGrids_.size() != blueprint_->partCount() ||
        (rotated && (!structure_ || structure_->partCount() != partGrids_.size())))
        return cutAxis_ ? std::nullopt : blueprint_->trace(start, end);

    std::optional<VoxelHit> nearest;
    for (std::size_t part = 0; part < partGrids_.size(); ++part)
    {
        if (!partMeshes_[part]) continue;
        const auto& grid = partGrids_[part];
        const auto pivot = rotated ? structure_->pivots()[part] : glm::vec3{0};
        const auto inverse = part == 0 || !rotated ? neutralPartRotation : glm::conjugate(controls[part - 1].rotation);
        auto hit = grid.trace(pivot + inverse * (start - pivot), pivot + inverse * (end - pivot));
        if (!hit || (nearest && nearest->fraction <= hit->fraction)) continue;
        hit->cell = blueprint_->cellAt(grid.center(hit->cell));
        nearest = hit;
    }
    return nearest;
}

std::optional<AircraftEditorScene::RotationTarget> AircraftEditorScene::rotationTarget() const
{
    if (tool_ != Tool::pointer || testing_) return std::nullopt;
    const auto& components = blueprint_->layout();
    if (mode_ == Mode::parts && selectedPropeller_ && *selectedPropeller_ < components.propellers.size())
    {
        const auto& propeller = components.propellers[*selectedPropeller_];
        const auto pose = AirplaneMesh::propellerTransform(blueprint_->mountPosition(propeller.cell), propeller);
        return RotationTarget{{PartKind::propeller, *selectedPropeller_}, pose.position, propeller.rotation};
    }
    if (mode_ == Mode::parts && selectedWheel_ && *selectedWheel_ < components.wheels.size())
    {
        const auto& wheel = components.wheels[*selectedWheel_];
        return RotationTarget{{PartKind::wheel, *selectedWheel_}, blueprint_->mountPosition(wheel.cell), wheel.rotation};
    }
    if (mode_ == Mode::controls && selectedControl_ && *selectedControl_ < components.controls.size() && structure_)
    {
        const auto part = *selectedControl_ + 1;
        if (part < structure_->partCount() && part < partMeshes_.size() && partMeshes_[part])
            return RotationTarget{{PartKind::control, *selectedControl_}, structure_->pivots()[part], components.controls[*selectedControl_].rotation};
    }
    return std::nullopt;
}

glm::quat AircraftEditorScene::previewRotation(PartSelection part, glm::quat rotation) const
{
    if (!rotationDrag_ || rotationDrag_->target.part != part || rotationDrag_->angle == 0) return rotation;
    const auto result = glm::normalize(glm::angleAxis(rotationDrag_->angle, axes[rotationDrag_->axis]) * rotationDrag_->target.rotation);
    return result.w < 0 ? -result : result;
}

std::optional<AircraftEditorScene::RotationGizmo> AircraftEditorScene::rotationGizmo(const Layout& placement) const
{
    const auto target = rotationTarget();
    if (!target) return std::nullopt;
    const auto projection = camera().projection(placement.size.x / placement.size.y);
    const auto viewProjection = projection * camera().view();
    const auto origin = viewProjection * glm::vec4{target->pivot, 1};
    if (origin.w <= 0.03f) return std::nullopt;
    RotationGizmo gizmo;
    gizmo.center = screenPoint(origin, placement.size);
    const float radius = 2.0f * ringRadius * origin.w / (placement.size.y * projection[1][1]);
    for (std::size_t axis = 0; axis < axes.size(); ++axis)
    {
        const auto u = axes[(axis + 1) % 3];
        const auto v = axes[(axis + 2) % 3];
        auto& ring = gizmo.rings[axis];
        for (std::size_t i = 0; i < ring.size(); ++i)
        {
            const float angle = glm::two_pi<float>() * static_cast<float>(i) / RotationGizmo::segments;
            const auto point = target->pivot + radius * (std::cos(angle) * u + std::sin(angle) * v);
            const auto clip = viewProjection * glm::vec4{point, 1};
            if (clip.w <= 0.03f) return std::nullopt;
            ring[i] = screenPoint(clip, placement.size);
        }
    }
    return gizmo;
}

std::optional<AircraftEditorScene::RotationDrag> AircraftEditorScene::pickRotationHandle(const Layout& placement) const
{
    const auto gizmo = rotationGizmo(placement);
    if (!gizmo) return std::nullopt;
    const auto target = *rotationTarget();
    std::optional<RotationDrag> selected;
    float distance = 7.0f;
    for (int axis = 0; axis < static_cast<int>(axes.size()); ++axis)
    {
        const auto& ring = gizmo->rings[axis];
        for (std::size_t i = 1; i < ring.size(); ++i)
        {
            const auto start = ring[i - 1];
            const auto step = ring[i] - start;
            const float length = glm::length(step);
            if (length < 0.05f) continue;
            const auto tangent = step / length;
            const auto closest = start + tangent * std::clamp(glm::dot(pointer_ - start, tangent), 0.0f, length);
            const float gap = glm::distance(closest, pointer_);
            if (gap >= distance) continue;
            distance = gap;
            const float pixels = length * RotationGizmo::segments / glm::two_pi<float>();
            selected = RotationDrag{target, axis, pointer_, tangent, std::max(pixels, 34.0f)};
        }
    }
    if (selected) selected->startRadial = ringRadial(target, selected->axis, pointer_, placement.size);
    return selected;
}

std::optional<glm::vec3> AircraftEditorScene::ringRadial(const RotationTarget& target, int axis,
                                                        glm::vec2 pointer, glm::vec2 size) const
{
    const auto eye = camera().position();
    const auto towardPivot = target.pivot - eye;
    const auto normal = axes[axis];
    const float depth = glm::dot(towardPivot, normal);
    if (std::abs(depth) < 0.28f * glm::length(towardPivot)) return std::nullopt;
    const auto ray = rayEnd(size, pointer) - eye;
    const float divisor = glm::dot(ray, normal);
    if (std::abs(divisor) < 1e-3f || depth / divisor <= 0) return std::nullopt;
    const auto radial = ray * (depth / divisor) - towardPivot;
    if (glm::dot(radial, radial) < 1e-4f) return std::nullopt;
    return glm::normalize(radial);
}

void AircraftEditorScene::selectPart(glm::vec2 windowSize, glm::vec2 cursor)
{
    report();
    const auto start = camera().position();
    const auto end = rayEnd(windowSize, cursor);
    const auto hit = traceVoxels(start, end);
    float fraction = hit ? hit->fraction : 1.0f;
    const auto& components = blueprint_->layout();
    if (mode_ == Mode::controls)
    {
        selectedControl_.reset();
        if (hit)
            if (const auto group = blueprint_->group(hit->cell)) selectedControl_ = group - 1u;
        return;
    }

    enum class Picked { none, module, propeller, wheel };
    Picked picked = Picked::none;
    std::size_t index = 0;
    if (hit)
        if (const auto module = blueprint_->moduleAt(hit->cell))
        {
            picked = Picked::module;
            index = *module;
        }
    const auto ray = end - start;
    const float length = glm::length(ray);
    const auto direction = ray / length;
    // Propellers and wheels are picked by a sphere around the hub.
    const auto sphere = [&](glm::vec3 center, float radius) -> std::optional<float> {
        const auto offset = center - start;
        const float along = glm::dot(direction, offset);
        const auto side = offset - direction * along;
        const float approach = radius * radius - glm::dot(side, side);
        if (approach < 0) return std::nullopt;
        const float contact = (along - std::sqrt(approach)) / length;
        return contact >= 0 ? std::optional{contact} : std::nullopt;
    };
    for (std::size_t i = 0; i < components.propellers.size(); ++i)
    {
        const auto& propeller = components.propellers[i];
        if (hidden(propeller.cell)) continue;
        const auto pose = AirplaneMesh::propellerTransform(blueprint_->mountPosition(propeller.cell), propeller);
        const auto contact = sphere(pose.position + pose.rotation * glm::vec3{0, 0, -0.15f}, 0.3f);
        if ((contact && *contact < fraction) || (picked == Picked::none && hit && hit->cell == propeller.cell))
        {
            if (contact) fraction = std::min(fraction, *contact);
            picked = Picked::propeller;
            index = i;
        }
    }
    for (std::size_t i = 0; i < components.wheels.size(); ++i)
        if (const auto hub = blueprint_->wheelHub(i); hub && !hidden(components.wheels[i].cell))
        {
            const auto contact = sphere(*hub, LandingGear::tireRadius);
            if ((contact && *contact < fraction) || (picked == Picked::none && hit && hit->cell == components.wheels[i].cell))
            {
                if (contact) fraction = std::min(fraction, *contact);
                picked = Picked::wheel;
                index = i;
            }
        }

    selectedModule_.reset();
    selectedPropeller_.reset();
    selectedWheel_.reset();
    switch (picked)
    {
    case Picked::module:
        selectedModule_ = index;
        message_ = std::string(components.modules[index].info().name) + " SELECTED   R TURNS   G MOVES   DELETE REMOVES";
        break;
    case Picked::propeller:
        selectedPropeller_ = index;
        message_ = "PROPELLER SELECTED   DRAG A RING TO TILT   R REVERSES   DELETE REMOVES";
        break;
    case Picked::wheel:
        selectedWheel_ = index;
        message_ = "WHEEL SELECTED   DRAG A RING TO TILT   S STEERING   [ ] STRUT   DELETE REMOVES";
        break;
    case Picked::none: break;
    }
}

void AircraftEditorScene::updateRotation(bool released, bool cancel, bool snap)
{
    if (cancel)
    {
        rotationDrag_.reset();
        return;
    }
    auto& drag = *rotationDrag_;
    if (drag.startRadial)
    {
        if (const auto radial = ringRadial(drag.target, drag.axis, pointer_, placement_.size))
        {
            const float angle = std::atan2(glm::dot(axes[drag.axis], glm::cross(*drag.startRadial, *radial)),
                                          glm::dot(*drag.startRadial, *radial));
            drag.rawAngle += std::remainder(angle - drag.rawAngle, glm::two_pi<float>());
        }
    }
    else drag.rawAngle = glm::dot(pointer_ - drag.pointer, drag.tangent) / drag.pixelsPerRadian;
    constexpr float increment = glm::pi<float>() / 12.0f;
    drag.angle = snap ? std::round(drag.rawAngle / increment) * increment : drag.rawAngle;
    if (!released) return;
    const auto part = drag.target.part;
    const auto previous = drag.target.rotation;
    const auto rotation = previewRotation(part, previous);
    rotationDrag_.reset();
    if (rotation == previous) return;

    beginEdit();
    switch (part.kind)
    {
    case PartKind::control: blueprint_->control(part.index).rotation = rotation; break;
    case PartKind::propeller: blueprint_->propeller(part.index).rotation = rotation; break;
    case PartKind::wheel: blueprint_->wheel(part.index).rotation = rotation; break;
    }
    edited();
}

std::array<glm::vec2, 3> AircraftEditorScene::viewAxisTips(const Layout& placement) const
{
    const auto center = placement.viewport.position + viewGizmoOffset;
    const glm::mat3 view(camera().view());
    std::array<glm::vec2, 3> tips;
    for (std::size_t i = 0; i < tips.size(); ++i)
        tips[i] = center + glm::vec2(view * axes[i]) * glm::vec2{31, -31};
    return tips;
}

bool AircraftEditorScene::snapViewAxis(const Layout& placement)
{
    const auto tips = viewAxisTips(placement);
    const auto nearest = std::ranges::min_element(tips, {}, [&](glm::vec2 tip) { return glm::distance(tip, pointer_); });
    if (glm::distance(*nearest, pointer_) > 10.0f) return false;
    const auto axis = nearest - tips.begin();
    if (axis == 0) azimuth_ = glm::half_pi<float>();
    if (axis == 2) azimuth_ = glm::pi<float>();
    elevation_ = axis == 1 ? glm::half_pi<float>() - 0.001f : 0.0f;
    updateCamera();
    return true;
}

void AircraftEditorScene::drawGizmos(UiCanvas& canvas, const Layout& placement) const
{
    const auto center = placement.viewport.position + viewGizmoOffset;
    const auto tips = viewAxisTips(placement);
    canvas.circle(center, 42, 1.0f, {0.55f, 0.73f, 0.78f, 0.40f}, 40);
    for (std::size_t axis = 0; axis < tips.size(); ++axis)
    {
        const auto tip = tips[axis];
        if (glm::distance(center, tip) > 1) canvas.line(center, tip, 2, colors[axis]);
        canvas.circle(tip, 9, 1.5f, colors[axis], 18);
        canvas.text(tip - canvas.measureText(labels[axis], 1.2f) * 0.5f, labels[axis], 1.2f, colors[axis]);
    }

    const auto gizmo = rotationGizmo(placement);
    if (!gizmo) return;
    const auto hovered = rotationDrag_ ? rotationDrag_ : (placement.viewport.contains(pointer_) ? pickRotationHandle(placement) : std::nullopt);
    for (int axis = 0; axis < static_cast<int>(axes.size()); ++axis)
    {
        const auto& ring = gizmo->rings[axis];
        const bool active = hovered && hovered->axis == axis;
        const auto color = colors[axis] * glm::vec4{1, 1, 1, rotationDrag_ && !active ? 0.35f : 1.0f};
        for (std::size_t i = 1; i < ring.size(); ++i)
            if (glm::distance(ring[i - 1], ring[i]) > 0.05f) canvas.line(ring[i - 1], ring[i], active ? 3.5f : 2.2f, color);
    }
    canvas.circle(gizmo->center, 3, 1.2f, glm::vec4{1}, 12);
    if (rotationDrag_)
    {
        char text[32];
        std::snprintf(text, sizeof(text), "%s %+.0f DEG", labels[rotationDrag_->axis], glm::degrees(rotationDrag_->angle));
        const auto at = gizmo->center + glm::vec2{-canvas.measureText(text, 1.2f).x * 0.5f, ringRadius + 10};
        canvas.text(at, text, 1.2f, colors[rotationDrag_->axis]);
    }
}
