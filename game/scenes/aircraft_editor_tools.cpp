#include "aircraft_editor_scene.h"

#include <algorithm>
#include <cmath>

#include "aircraft_editor_style.h"
#include "flight/aircraft_structure.h"

using namespace workshop;

namespace
{
    constexpr std::array<glm::ivec3, 6> neighbors{{{1, 0, 0}, {-1, 0, 0}, {0, 1, 0}, {0, -1, 0}, {0, 0, 1}, {0, 0, -1}}};
    constexpr std::size_t fillLimit = 200000;
    constexpr int boxLimit = 60000;

    template <class Visit>
    void forBox(glm::ivec3 low, glm::ivec3 high, Visit&& visit)
    {
        for (int z = low.z; z <= high.z; ++z)
            for (int y = low.y; y <= high.y; ++y)
                for (int x = low.x; x <= high.x; ++x) visit(glm::ivec3{x, y, z});
    }
}

void AircraftEditorScene::selectTool(Tool tool)
{
    if (tool != Tool::module) cancelMove();
    tool_ = tool;
    boxStart_.reset();
    lineStart_.reset();
    hingeStart_.reset();
    selectStart_.reset();
    stroke_.reset();
    testing_ = false;
    renaming_ = false;
    for (const auto& info : tools)
        if (info.tool == tool && info.mode == mode_) message_ = info.help;
    if (tool == Tool::module)
        message_ = "PLACING " + std::string(moduleModels[moduleModel_].name) +
                   "   CLICK A FACE   SHIFT CLICK EMBEDS IT IN STRUCTURE   R TURNS   ESC STOPS";
    if (tool == Tool::assign || tool == Tool::hinge)
    {
        if (!selectedControl_ && !blueprint_->layout().controls.empty()) selectedControl_ = 0;
        if (!selectedControl_) message_ = "ADD A CONTROL GROUP FIRST   + GROUP OR + L/R PAIR";
    }
    if (tool == Tool::propeller || tool == Tool::wheel || tool == Tool::module)
    {
        selectedModule_.reset();
        selectedPropeller_.reset();
        selectedWheel_.reset();
    }
    if (tool == Tool::pointer) report();
}

void AircraftEditorScene::clearSelection()
{
    selection_.reset();
    selectStart_.reset();
}

std::vector<glm::ivec3> AircraftEditorScene::stamp(glm::ivec3 center) const
{
    std::vector<glm::ivec3> cells;
    const int r = brushRadius_;
    for (int z = -r; z <= r; ++z)
        for (int y = -r; y <= r; ++y)
            for (int x = -r; x <= r; ++x)
                if (!sphereBrush_ || static_cast<float>(x * x + y * y + z * z) <= static_cast<float>(r * r) + 0.5f * static_cast<float>(r))
                    cells.push_back(center + glm::ivec3{x, y, z});
    return cells;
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
        if (!value || moduleVoxel(value)) return false;
        const auto next = block ? encodeVoxel(block_, voxelColor(value)) : encodeVoxel(voxelBlock(value), color_);
        return blueprint_->setVoxel(target, next, blueprint_->group(target));
    };
    bool changed = recolor(cell);
    if (mirror_)
        if (const auto mirror = mirrored(cell)) changed |= recolor(*mirror);
    return changed;
}

bool AircraftEditorScene::placeStamp(glm::ivec3 cell, std::uint8_t group)
{
    bool changed = false;
    for (const auto target : stamp(cell)) changed |= place(target, group);
    return changed;
}

bool AircraftEditorScene::eraseStamp(glm::ivec3 cell)
{
    bool changed = false;
    for (const auto target : stamp(cell)) changed |= blueprint_->inBounds(target) && erase(target);
    return changed;
}

bool AircraftEditorScene::paintStamp(glm::ivec3 cell, bool block)
{
    bool changed = false;
    for (const auto target : stamp(cell)) changed |= blueprint_->inBounds(target) && paint(target, block);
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
    if (extent.x * extent.y * extent.z > boxLimit)
    {
        message_ = format("BOX TOO LARGE   AT MOST %d CELLS", boxLimit);
        return;
    }
    beginEdit();
    bool changed = false;
    forBox(low, high, [&](glm::ivec3 cell) { changed |= remove ? erase(cell) : place(cell, 0); });
    if (changed)
    {
        edited();
        message_ = format(remove ? "CLEARED %d X %d X %d" : "FILLED %d X %d X %d", extent.x, extent.y, extent.z);
    }
    else pending_.reset();
}

std::vector<glm::ivec3> AircraftEditorScene::lineCells(glm::ivec3 first, glm::ivec3 last) const
{
    std::vector<glm::ivec3> cells;
    const auto delta = last - first;
    const int steps = std::max({std::abs(delta.x), std::abs(delta.y), std::abs(delta.z)});
    for (int i = 0; i <= steps; ++i)
    {
        const float t = steps ? static_cast<float>(i) / static_cast<float>(steps) : 0.0f;
        const auto cell = glm::ivec3(glm::round(glm::vec3(first) + glm::vec3(delta) * t));
        if (blueprint_->inBounds(cell)) cells.push_back(cell);
    }
    return cells;
}

void AircraftEditorScene::applyLine(glm::ivec3 first, glm::ivec3 last, bool remove)
{
    beginEdit();
    bool changed = false;
    const auto cells = lineCells(first, last);
    for (const auto cell : cells) changed |= remove ? eraseStamp(cell) : placeStamp(cell, 0);
    if (changed)
    {
        edited();
        message_ = format(remove ? "CUT A LINE OF %zu CELLS" : "DREW A LINE OF %zu CELLS", cells.size());
    }
    else pending_.reset();
}

void AircraftEditorScene::floodFill(glm::ivec3 seed, bool block)
{
    const auto value = blueprint_->voxel(seed);
    if (!value || moduleVoxel(value))
    {
        message_ = "FILL WORKS ON STRUCTURE VOXELS";
        return;
    }
    const auto group = blueprint_->group(seed);
    std::vector<glm::ivec3> region{seed};
    std::vector<bool> visited(static_cast<std::size_t>(AircraftBlueprint::size.x) * AircraftBlueprint::size.y * AircraftBlueprint::size.z);
    const auto index = [](glm::ivec3 c) {
        return (static_cast<std::size_t>(c.z) * AircraftBlueprint::size.y + c.y) * AircraftBlueprint::size.x + c.x;
    };
    visited[index(seed)] = true;
    for (std::size_t head = 0; head < region.size() && region.size() < fillLimit; ++head)
        for (const auto step : neighbors)
        {
            const auto next = region[head] + step;
            if (!blueprint_->inBounds(next) || visited[index(next)]) continue;
            visited[index(next)] = true;
            if (blueprint_->voxel(next) == value && blueprint_->group(next) == group) region.push_back(next);
        }
    beginEdit();
    bool changed = false;
    for (const auto cell : region) changed |= paint(cell, block);
    if (changed)
    {
        edited();
        message_ = format(block ? "CHANGED THE BLOCK OF %zu VOXELS" : "RECOLORED %zu VOXELS", region.size());
    }
    else pending_.reset();
}

void AircraftEditorScene::moveSelection(glm::ivec3 step, bool copy)
{
    if (!selection_) return;
    const auto low = selection_->low + step, high = selection_->high + step;
    if (!blueprint_->inBounds(low) || !blueprint_->inBounds(high))
    {
        message_ = "THE SELECTION WOULD LEAVE THE BUILD VOLUME";
        return;
    }
    std::vector<std::tuple<glm::ivec3, std::uint8_t, std::uint8_t>> content;
    forBox(selection_->low, selection_->high, [&](glm::ivec3 cell) {
        const auto value = blueprint_->voxel(cell);
        if (value && !moduleVoxel(value)) content.emplace_back(cell, value, blueprint_->group(cell));
    });
    beginEdit();
    bool changed = false;
    if (!copy)
        for (const auto& [cell, value, group] : content) changed |= blueprint_->setVoxel(cell, 0);
    for (const auto& [cell, value, group] : content) changed |= blueprint_->setVoxel(cell + step, value, group);
    selection_ = Selection{low, high};
    if (changed)
    {
        edited();
        message_ = copy ? "COPIED THE SELECTION   KEEP MOVING TO PLACE IT" : "MOVED THE SELECTION";
    }
    else pending_.reset();
}

void AircraftEditorScene::selectionAction(const char* name,
                                          const std::function<bool(glm::ivec3, std::uint8_t, std::uint8_t)>& apply)
{
    if (!selection_) return;
    beginEdit();
    bool changed = false;
    forBox(selection_->low, selection_->high, [&](glm::ivec3 cell) {
        const auto value = blueprint_->voxel(cell);
        if (!moduleVoxel(value)) changed |= apply(cell, value, blueprint_->group(cell));
    });
    if (changed)
    {
        edited();
        message_ = name;
    }
    else
    {
        pending_.reset();
        message_ = "NOTHING IN THE SELECTION CHANGED";
    }
}

void AircraftEditorScene::hollowSelection()
{
    if (!selection_) return;
    // Interior voxels are those enclosed on all six sides.
    std::vector<glm::ivec3> interior;
    forBox(selection_->low, selection_->high, [&](glm::ivec3 cell) {
        const auto value = blueprint_->voxel(cell);
        if (!value || moduleVoxel(value)) return;
        if (std::ranges::all_of(neighbors, [&](glm::ivec3 step) {
                return blueprint_->inBounds(cell + step) && blueprint_->voxel(cell + step);
            }))
            interior.push_back(cell);
    });
    beginEdit();
    bool changed = false;
    for (const auto cell : interior) changed |= blueprint_->setVoxel(cell, 0);
    if (changed)
    {
        edited();
        message_ = format("HOLLOWED OUT %zu VOXELS", interior.size());
    }
    else
    {
        pending_.reset();
        message_ = "THE SELECTION IS ALREADY HOLLOW";
    }
}

void AircraftEditorScene::flipSelection()
{
    if (!selection_) return;
    std::vector<std::tuple<glm::ivec3, std::uint8_t, std::uint8_t>> content;
    forBox(selection_->low, selection_->high, [&](glm::ivec3 cell) {
        const auto value = blueprint_->voxel(cell);
        if (value && !moduleVoxel(value)) content.emplace_back(cell, value, blueprint_->group(cell));
    });
    beginEdit();
    bool changed = false;
    for (const auto& [cell, value, group] : content)
        if (const auto mirror = mirrored(cell))
            if (!moduleVoxel(blueprint_->voxel(*mirror))) changed |= blueprint_->setVoxel(*mirror, value, mirrorGroup(group, true));
    if (changed)
    {
        edited();
        message_ = "MIRRORED THE SELECTION ACROSS THE CENTERLINE";
    }
    else pending_.reset();
}

std::optional<AircraftEditorScene::Placement> AircraftEditorScene::modulePlacement(const Hover& hover, bool embed) const
{
    ModuleMount module{moduleModel_, glm::ivec3{0}, moduleOrientation_};
    if (module.kind() == ModuleKind::pilot) module.orientation = 0;
    const auto size = module.size();
    const auto normal = glm::ivec3(hover.normal);
    // Centered on the hovered cell across the face, and outside it unless embedded.
    auto low = hover.cell - size / 2;
    if (!embed)
        for (int axis = 0; axis < 3; ++axis)
        {
            if (normal[axis] > 0) low[axis] = hover.cell[axis] + 1;
            if (normal[axis] < 0) low[axis] = hover.cell[axis] - size[axis];
        }
    const int center = blueprint_->cellAt({AircraftBlueprint::cellSize * 0.5f, 0, 0}).x;
    // Mirroring snaps a box that crosses the centerline onto it.
    if (mirror_ && low.x < center && low.x + size.x > center) low.x = center - size.x / 2;
    module.cell = low;

    Placement result{module};
    // A box entirely on one side gets a twin on the other; a moved part keeps its own place.
    const bool oneSide = low.x + size.x <= center || low.x >= center;
    if (mirror_ && oneSide && !moveOrigin_ && module.kind() != ModuleKind::pilot)
    {
        auto twin = module;
        twin.cell.x = 2 * center - (low.x + size.x);
        result.mirror = twin;
    }
    const auto& layout = blueprint_->layout();
    const std::size_t count = result.mirror ? 2 : 1;
    if (layout.modules.size() + count > AircraftLayout::maxModules) result.blocked = true;
    if (module.kind() == ModuleKind::pilot && layout.pilot()) result.blocked = true;
    if (module.kind() == ModuleKind::fuel && layout.moduleCount(ModuleKind::fuel) + count > AircraftLayout::maxTanks) result.blocked = true;
    if (module.kind() == ModuleKind::ammo && layout.moduleCount(ModuleKind::ammo) + count > AircraftLayout::maxAmmoBoxes) result.blocked = true;
    for (const auto& candidate : {std::optional{module}, result.mirror})
    {
        if (!candidate) continue;
        const auto high = candidate->cell + candidate->size() - 1;
        if (!blueprint_->inBounds(candidate->cell) || !blueprint_->inBounds(high))
        {
            result.blocked = true;
            continue;
        }
        forBox(candidate->cell, high, [&](glm::ivec3 cell) {
            const auto value = blueprint_->voxel(cell);
            if (!value) return;
            if (moduleVoxel(value) || blueprint_->group(cell)) result.blocked = true;
            else result.replaces = true;
        });
    }
    return result;
}

bool AircraftEditorScene::placeModule(const Placement& placement)
{
    if (placement.blocked) return false;
    for (const auto& module : {std::optional{placement.module}, placement.mirror})
    {
        if (!module) continue;
        forBox(module->cell, module->cell + module->size() - 1, [&](glm::ivec3 cell) { blueprint_->setVoxel(cell, 0); });
        if (!blueprint_->addModule(*module)) return false;
    }
    return true;
}

void AircraftEditorScene::pickUpModule(std::size_t index)
{
    if (moveOrigin_ || index >= blueprint_->layout().modules.size()) return;
    const auto module = blueprint_->layout().modules[index];
    moveOrigin_ = blueprint_->snapshot();
    blueprint_->removeModule(index);
    moduleModel_ = module.model;
    moduleOrientation_ = module.orientation;
    selectedModule_.reset();
    meshesDirty_ = reportDirty_ = true;
    tool_ = Tool::module;
    message_ = "MOVING " + std::string(module.info().name) + "   CLICK TO DROP IT   SHIFT EMBEDS   R TURNS   ESC CANCELS";
}

void AircraftEditorScene::cancelMove()
{
    if (!moveOrigin_) return;
    blueprint_->restore(*moveOrigin_);
    moveOrigin_.reset();
    meshesDirty_ = reportDirty_ = true;
    tool_ = Tool::pointer;
}

void AircraftEditorScene::turnModule(std::size_t index)
{
    const auto original = blueprint_->layout().modules.at(index);
    if (original.kind() == ModuleKind::pilot)
    {
        message_ = "THE PILOT ALWAYS FACES FORWARD";
        return;
    }
    beginEdit();
    blueprint_->removeModule(index);
    auto turned = original;
    turned.orientation = static_cast<std::uint8_t>((original.orientation + 1) % 3);
    // Turn about the box center.
    turned.cell = original.cell + original.size() / 2 - turned.size() / 2;
    if (blueprint_->addModule(turned))
    {
        selectedModule_ = blueprint_->layout().modules.size() - 1;
        edited();
        message_ = std::string(original.info().name) + " TURNED";
    }
    else
    {
        blueprint_->restore(*pending_);
        pending_.reset();
        message_ = "NO ROOM TO TURN IT   CLEAR THE STRUCTURE AROUND IT";
    }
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
    edited();
    tool_ = Tool::assign;
    message_ = "DRAG OVER VOXELS TO ADD THEM TO " + blueprint_->layout().controls[*selectedControl_].name +
               "   PICK ITS AXES WITH P R Y";
}

void AircraftEditorScene::deleteSelection()
{
    if (mode_ == Mode::structure)
    {
        if (selection_) selectionAction("CLEARED THE SELECTION", [&](glm::ivec3 cell, std::uint8_t, std::uint8_t) {
            return blueprint_->setVoxel(cell, 0);
        });
        return;
    }
    beginEdit();
    bool changed = false;
    if (mode_ == Mode::controls && selectedControl_)
    {
        changed = blueprint_->removeControl(*selectedControl_);
        selectedControl_.reset();
        renaming_ = false;
    }
    else if (mode_ == Mode::parts && selectedModule_)
    {
        changed = blueprint_->removeModule(*selectedModule_);
        selectedModule_.reset();
    }
    else if (mode_ == Mode::parts && selectedPropeller_)
    {
        changed = blueprint_->removePropeller(*selectedPropeller_);
        selectedPropeller_.reset();
    }
    else if (mode_ == Mode::parts && selectedWheel_)
    {
        changed = blueprint_->removeWheel(*selectedWheel_);
        selectedWheel_.reset();
    }
    if (changed)
    {
        edited();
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
            edited();
            message_ = std::move(done);
        }
        else
        {
            pending_.reset();
            if (!failed.empty()) message_ = std::move(failed);
        }
    };
    switch (tool_)
    {
    case Tool::pointer:
        return;
    case Tool::module:
    {
        if (right)
        {
            if (const auto module = blueprint_->moduleAt(cell); module && !moveOrigin_)
            {
                beginEdit();
                const std::string name(layout.modules[*module].info().name);
                finish(blueprint_->removeModule(*module), name + " REMOVED", "");
            }
            return;
        }
        const auto placement = modulePlacement(hover, shift);
        if (!placement || placement->blocked)
        {
            message_ = "NO ROOM THERE   PARTS AND CONTROL SURFACES BLOCK IT";
            return;
        }
        const std::string name(placement->module.info().name);
        if (moveOrigin_)
        {
            if (!placeModule(*placement)) return;
            undo_.push_back(std::move(*moveOrigin_));
            redo_.clear();
            moveOrigin_.reset();
            pending_.reset();
            edited();
            selectedModule_ = blueprint_->layout().modules.size() - 1;
            tool_ = Tool::pointer;
            message_ = name + " MOVED";
            return;
        }
        beginEdit();
        finish(placeModule(*placement), name + (placement->mirror ? " PAIR PLACED" : " PLACED") +
               (placement->replaces ? "   IT REPLACED THE STRUCTURE IN ITS WAY" : ""), "NO ROOM THERE");
        return;
    }
    case Tool::propeller:
    {
        beginEdit();
        for (std::size_t i = 0; i < layout.propellers.size(); ++i)
            if (layout.propellers[i].cell == cell)
            {
                selectedPropeller_ = i;
                if (right)
                {
                    finish(blueprint_->removePropeller(i), "PROPELLER REMOVED", "");
                    selectedPropeller_.reset();
                }
                else
                {
                    pending_.reset();
                    message_ = "PROPELLER SELECTED   R REVERSES   DELETE REMOVES";
                }
                return;
            }
        if (!left)
        {
            pending_.reset();
            return;
        }
        const bool full = layout.propellers.size() >= AircraftLayout::maxPropellers;
        const bool added = blueprint_->addPropeller({cell, hover.normal, hover.normal});
        if (added) selectedPropeller_ = blueprint_->layout().propellers.size() - 1;
        finish(added, "PROPELLER MOUNTED   IT SHARES THE ENGINE POWER WITH THE OTHERS",
               full ? "AT MOST 8 PROPELLERS" : "PROPELLERS MOUNT ON FIXED VOXELS");
        return;
    }
    case Tool::wheel:
    {
        beginEdit();
        for (std::size_t i = 0; i < layout.wheels.size(); ++i)
            if (layout.wheels[i].cell == cell)
            {
                selectedWheel_ = i;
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
        if (added) selectedWheel_ = blueprint_->layout().wheels.size() - 1;
        finish(added, "WHEEL MOUNTED   S STEERING   [ ] STRUT LENGTH",
               full ? "AT MOST 8 WHEELS" : "WHEELS MOUNT ON FIXED VOXELS");
        return;
    }
    case Tool::hinge:
    {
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
    case Tool::line:
    {
        const auto point = right ? cell : cell + glm::ivec3(hover.normal);
        if (!lineStart_)
        {
            lineStart_ = point;
            lineErase_ = right;
            message_ = right ? "RIGHT CLICK THE END OF THE CUT" : "CLICK THE END OF THE LINE   THE BRUSH SETS ITS THICKNESS";
            return;
        }
        applyLine(*lineStart_, point, lineErase_);
        lineStart_.reset();
        return;
    }
    case Tool::fill:
        if (left) floodFill(cell, shift);
        return;
    case Tool::select:
    {
        if (right)
        {
            clearSelection();
            message_ = "SELECTION CLEARED";
            return;
        }
        if (!selectStart_)
        {
            selectStart_ = cell;
            selection_.reset();
            message_ = "CLICK THE OPPOSITE CORNER";
            return;
        }
        selection_ = Selection{glm::min(*selectStart_, cell), glm::max(*selectStart_, cell)};
        selectStart_.reset();
        const auto extent = selection_->high - selection_->low + 1;
        message_ = format("SELECTED %d X %d X %d   ARROWS AND PGUP PGDN MOVE   CTRL COPIES", extent.x, extent.y, extent.z);
        return;
    }
    case Tool::assign:
    {
        if (!selectedControl_ && left)
        {
            message_ = "ADD OR SELECT A CONTROL GROUP FIRST";
            return;
        }
        beginEdit();
        stroke_ = Stroke{right};
        if (assign(cell, right ? 0 : static_cast<std::uint8_t>(*selectedControl_ + 1))) edited();
        return;
    }
    case Tool::paint:
        beginEdit();
        stroke_ = Stroke{false};
        if (paintStamp(cell, shift)) edited();
        return;
    case Tool::place:
    case Tool::erase:
    {
        beginEdit();
        const bool removing = tool_ == Tool::erase || right;
        const auto normal = glm::ivec3(hover.normal);
        const int axis = normal.x != 0 ? 0 : normal.y != 0 ? 1 : 2;
        const auto target = removing ? cell : cell + normal;
        const auto group = moduleVoxel(blueprint_->voxel(cell)) ? std::uint8_t{0} : blueprint_->group(cell);
        stroke_ = Stroke{removing, axis, target[axis], group};
        const bool changed = removing ? eraseStamp(target) : placeStamp(target, group);
        if (changed) edited();
        return;
    }
    }
}
