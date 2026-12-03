#include "aircraft_workshop.h"

#include <algorithm>
#include <cmath>
#include <tuple>

#include "aircraft_editor_style.h"
#include "flight/airplane_mesh.h"

using namespace workshop;

namespace
{
    constexpr std::array<glm::ivec3, 6> neighbors{{{1, 0, 0}, {-1, 0, 0}, {0, 1, 0}, {0, -1, 0}, {0, 0, 1}, {0, 0, -1}}};
    constexpr std::size_t fillLimit = 200000;
    constexpr int boxLimit = 60000;
}

void AircraftWorkshop::buildStructurePanel(float y)
{
    const auto heading = [&](std::string text) {
        labels_.push_back({{panelX, y}, std::move(text), muted, 1.0f});
        y += 14;
    };
    buildToolBar(y);

    heading("BRUSH   [ ] SIZE");
    for (int radius = 0; radius < 3; ++radius)
    {
        auto& button = addButton({{panelX + static_cast<float>(radius) * 31, y}, {28, 22}}, std::to_string(radius * 2 + 1),
                           [this, radius] { brushRadius_ = radius; });
        button.active = brushRadius_ == radius;
        button.small = true;
    }
    for (int shape = 0; shape < 2; ++shape)
    {
        auto& button = addButton({{panelX + 96 + static_cast<float>(shape) * 53, y}, {50, 22}}, shape ? "SPHERE" : "CUBE",
                           [this, shape] { sphereBrush_ = shape == 1; });
        button.active = sphereBrush_ == (shape == 1);
        button.small = true;
    }
    y += 30;

    heading("BLOCKS   MASS PER VOXEL");
    for (std::size_t i = 0; i < buildBlocks.size(); ++i)
    {
        const auto type = buildBlocks[i];
        const auto& info = blockInfo[static_cast<std::size_t>(type)];
        auto& button = addButton({{panelX, y}, {panelWidth, 20}}, format("%-10s %4.0f G", std::string(info.name).c_str(), info.mass * 1000),
                           [this, type] { block_ = type; });
        button.hint = std::to_string(i + 1);
        button.swatch = glm::vec4{blockColors[static_cast<std::size_t>(type)], 1};
        button.active = block_ == type;
        button.small = true;
        y += 22;
    }
    y += 6;

    heading("PAINT");
    for (std::uint8_t color = 1; color <= paintColorCount; ++color)
    {
        const auto index = color - 1;
        auto& button = addButton({{panelX + static_cast<float>(index % 6) * 33, y + static_cast<float>(index / 6) * 26}, {30, 22}}, "",
                           [this, color] { color_ = color; });
        button.swatch = glm::vec4{AirplaneMesh::paintColors[color], 1};
        button.active = color_ == color;
    }
    y += 60;

    if (selection_)
    {
        const auto extent = selection_->high - selection_->low + 1;
        heading(format("SELECTION  %d X %d X %d", extent.x, extent.y, extent.z));
        const float third = (panelWidth - 8) / 3;
        const std::array<std::pair<const char*, std::function<void()>>, 6> actions{{
            {"DELETE", [this] { deleteSelection(); }},
            {"HOLLOW", [this] { hollowSelection(); }},
            {"FLIP", [this] { flipSelection(); }},
            {"FILL", [this] {
                 selectionAction("FILLED THE SELECTION", [&](glm::ivec3 cell, std::uint8_t value, std::uint8_t) {
                     return !value && blueprint_->setVoxel(cell, encodeVoxel(block_, color_));
                 });
             }},
            {"PAINT", [this] {
                 selectionAction("PAINTED THE SELECTION", [&](glm::ivec3 cell, std::uint8_t value, std::uint8_t group) {
                     return value && blueprint_->setVoxel(cell, encodeVoxel(voxelBlock(value), color_), group);
                 });
             }},
            {"DESELECT", [this] { clearSelection(); }},
        }};
        for (std::size_t i = 0; i < actions.size(); ++i)
            addButton({{panelX + static_cast<float>(i % 3) * (third + 4), y + static_cast<float>(i / 3) * 26}, {third, 22}},
                actions[i].first, actions[i].second).small = true;
        y += 56;
    }

    auto& symmetry = addButton({{panelX, y}, {panelWidth, 22}}, "COPY LEFT TO RIGHT", [this] {
        beginEdit();
        bool changed = false;
        std::vector<std::tuple<glm::ivec3, std::uint8_t, std::uint8_t>> left;
        std::vector<glm::ivec3> right;
        blueprint_->forEachVoxel([&](glm::ivec3 cell, std::uint8_t voxel, std::uint8_t group) {
            if (moduleVoxel(voxel)) return;
            if (blueprint_->center(cell).x < 0) left.emplace_back(cell, voxel, group);
            else if (blueprint_->center(cell).x > 0) right.push_back(cell);
        });
        for (const auto cell : right) changed |= blueprint_->setVoxel(cell, 0);
        for (const auto& [cell, voxel, group] : left)
            if (const auto mirror = mirrored(cell)) changed |= blueprint_->setVoxel(*mirror, voxel, mirrorGroup(group, true));
        if (changed)
        {
            edited();
            message_ = "RIGHT SIDE REBUILT FROM THE LEFT";
        }
        else pending_.reset();
    });
    symmetry.small = true;
}

void AircraftWorkshop::clearSelection()
{
    selection_.reset();
    selectStart_.reset();
}

std::vector<glm::ivec3> AircraftWorkshop::stamp(glm::ivec3 center) const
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

std::optional<glm::ivec3> AircraftWorkshop::mirrored(glm::ivec3 cell) const
{
    const auto point = blueprint_->center(cell);
    const auto mirror = blueprint_->cellAt({-point.x, point.y, point.z});
    if (mirror == cell || !blueprint_->inBounds(mirror)) return std::nullopt;
    return mirror;
}

std::uint8_t AircraftWorkshop::mirrorGroup(std::uint8_t group, bool create)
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

bool AircraftWorkshop::place(glm::ivec3 cell, std::uint8_t group)
{
    if (!blueprint_->inBounds(cell) || blueprint_->voxel(cell)) return false;
    const auto value = encodeVoxel(block_, color_);
    bool changed = blueprint_->setVoxel(cell, value, group);
    if (mirror_)
        if (const auto mirror = mirrored(cell); mirror && !blueprint_->voxel(*mirror))
            changed |= blueprint_->setVoxel(*mirror, value, mirrorGroup(group, true));
    return changed;
}

bool AircraftWorkshop::erase(glm::ivec3 cell)
{
    bool changed = blueprint_->setVoxel(cell, 0);
    if (mirror_)
        if (const auto mirror = mirrored(cell)) changed |= blueprint_->setVoxel(*mirror, 0);
    return changed;
}

bool AircraftWorkshop::paint(glm::ivec3 cell, bool block)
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

bool AircraftWorkshop::placeStamp(glm::ivec3 cell, std::uint8_t group)
{
    bool changed = false;
    for (const auto target : stamp(cell)) changed |= place(target, group);
    return changed;
}

bool AircraftWorkshop::eraseStamp(glm::ivec3 cell)
{
    bool changed = false;
    for (const auto target : stamp(cell)) changed |= blueprint_->inBounds(target) && erase(target);
    return changed;
}

bool AircraftWorkshop::paintStamp(glm::ivec3 cell, bool block)
{
    bool changed = false;
    for (const auto target : stamp(cell)) changed |= blueprint_->inBounds(target) && paint(target, block);
    return changed;
}

bool AircraftWorkshop::assign(glm::ivec3 cell, std::uint8_t group)
{
    bool changed = blueprint_->setGroup(cell, group);
    if (mirror_)
        if (const auto mirror = mirrored(cell); mirror && blueprint_->voxel(*mirror))
            changed |= blueprint_->setGroup(*mirror, mirrorGroup(group, true));
    return changed;
}

void AircraftWorkshop::applyBox(glm::ivec3 first, glm::ivec3 last, bool remove)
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

std::vector<glm::ivec3> AircraftWorkshop::lineCells(glm::ivec3 first, glm::ivec3 last) const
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

void AircraftWorkshop::applyLine(glm::ivec3 first, glm::ivec3 last, bool remove)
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

void AircraftWorkshop::floodFill(glm::ivec3 seed, bool block)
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

void AircraftWorkshop::moveSelection(glm::ivec3 step, bool copy)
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

void AircraftWorkshop::selectionAction(const char* name,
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

void AircraftWorkshop::hollowSelection()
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

void AircraftWorkshop::flipSelection()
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
