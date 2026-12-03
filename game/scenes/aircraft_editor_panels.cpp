#include "aircraft_editor_scene.h"

#include <algorithm>
#include <cmath>
#include <glm/gtc/constants.hpp>

#include "aircraft_editor_style.h"
#include "flight/airplane_mesh.h"
#include "flight/aircraft_structure.h"
#include "flight/aircraft_weapon.h"
#include "ui/ui_canvas.h"

using namespace workshop;

namespace
{
    constexpr float panelX = 10;
    constexpr float panelWidth = leftWidth - 20;
}

std::optional<glm::vec2> AircraftEditorScene::buttonCenter(std::string_view label, std::size_t nth) const
{
    for (const auto& button : buttons_)
        if (button.label == label && nth-- == 0)
            return button.enabled ? std::optional{button.bounds.position + button.bounds.size * 0.5f} : std::nullopt;
    return std::nullopt;
}

void AircraftEditorScene::buildButtons(const Layout& placement)
{
    buttons_.clear();
    labels_.clear();
    marks_.clear();
    const auto size = placement.size;

    // File and history.
    float x = size.x - 10;
    const auto top = [&](std::string label, std::function<void()> action) -> Button& {
        const float width = static_cast<float>(label.size()) * 7.0f + 26.0f;
        x -= width;
        buttons_.push_back({{{x, 12}, {width, 28}}, std::move(label), {}, std::move(action)});
        x -= 6;
        return buttons_.back();
    };
    top("TEST FLY", [this] {
        if (report().flightReady) requestedFlight_ = true;
        else message_ = report().warnings.empty() ? "THE DESIGN IS NOT READY" : report().warnings.front();
    }).primary = true;
    top("REDO", [this] { redo(); }).enabled = !redo_.empty();
    top("UNDO", [this] { undo(); }).enabled = !undo_.empty();
    top("SAVE", [this] {
        try
        {
            blueprint_->save(blueprintFile);
            message_ = "SAVED AIRCRAFT.WINGS";
        }
        catch (const std::exception&) { message_ = "COULD NOT SAVE AIRCRAFT.WINGS"; }
    });
    top("LOAD", [this] {
        try { replaceDesign(AircraftBlueprint::load(blueprintFile), "LOADED AIRCRAFT.WINGS"); }
        catch (const std::exception&) { message_ = "AIRCRAFT.WINGS MISSING OR INVALID"; }
    });
    top("STOCK", [this] { replaceDesign(AircraftBlueprint::stock(), "STOCK AIRPLANE LOADED   UNDO TO GO BACK"); });
    top(confirmNew_ ? "CONFIRM NEW" : "NEW", [this] {
        if (!confirmNew_)
        {
            confirmNew_ = true;
            message_ = "CLICK CONFIRM NEW TO START A NEW DESIGN   UNDO CAN BRING THIS ONE BACK";
            return;
        }
        confirmNew_ = false;
        choosingEngine_ = true;
    }).active = confirmNew_;

    // Modes.
    for (std::size_t i = 0; i < modeNames.size(); ++i)
    {
        const auto mode = static_cast<Mode>(i);
        auto& tab = buttons_.emplace_back(Button{{{170 + static_cast<float>(i) * 100, 12}, {96, 28}}, modeNames[i], {},
                                                 [this, mode] { setMode(mode); }});
        tab.active = mode_ == mode;
    }

    float y = 62;
    switch (mode_)
    {
    case Mode::structure: buildStructurePanel(y); break;
    case Mode::parts: buildPartsPanel(y); break;
    case Mode::controls: buildControlsPanel(y); break;
    case Mode::loadout: buildLoadoutPanel(y); break;
    }
    buildInspector(placement);
    buildViewBar(placement);
    modalStart_ = buttons_.size();
    if (choosingEngine_) buildEngineChooser(placement);
}

namespace
{
    constexpr std::array<std::pair<AircraftEditorScene::Tool, int>, 13> toolIcons{{
        {Tool::place, 1}, {Tool::erase, 2}, {Tool::paint, 3}, {Tool::line, 4}, {Tool::box, 5}, {Tool::fill, 6},
        {Tool::select, 7}, {Tool::pointer, 8}, {Tool::propeller, 9}, {Tool::wheel, 10}, {Tool::assign, 11},
        {Tool::hinge, 12}, {Tool::module, 0}}};
}

void AircraftEditorScene::buildStructurePanel(float& y)
{
    const auto heading = [&](std::string text) {
        labels_.push_back({{panelX, y}, std::move(text), muted, 1.0f});
        y += 14;
    };
    const auto add = [&](Bounds bounds, std::string label, std::function<void()> action) -> Button& {
        buttons_.push_back({bounds, std::move(label), {}, std::move(action)});
        return buttons_.back();
    };
    heading("TOOLS");
    constexpr float column = (panelWidth - 4) / 2;
    std::size_t slot = 0;
    const auto gridBounds = [&] {
        const Bounds bounds{{panelX + static_cast<float>(slot % 2) * (column + 4), y + static_cast<float>(slot / 2) * 31}, {column, 28}};
        ++slot;
        return bounds;
    };
    for (const auto& info : tools)
    {
        if (info.mode != Mode::structure) continue;
        auto& button = add(gridBounds(), info.label, [this, tool = info.tool] { selectTool(tool); });
        button.icon = static_cast<Icon>(std::ranges::find(toolIcons, info.tool, &std::pair<Tool, int>::first)->second);
        button.hint = info.shortcut;
        button.active = tool_ == info.tool;
    }
    auto& mirror = add(gridBounds(), "MIRROR", [this] { mirror_ = !mirror_; });
    mirror.icon = Icon::mirror;
    mirror.hint = "M";
    mirror.active = mirror_;
    y += static_cast<float>((slot + 1) / 2) * 31 + 6;

    heading("BRUSH   [ ] SIZE");
    for (int radius = 0; radius < 3; ++radius)
    {
        auto& button = add({{panelX + static_cast<float>(radius) * 31, y}, {28, 22}}, std::to_string(radius * 2 + 1),
                           [this, radius] { brushRadius_ = radius; });
        button.active = brushRadius_ == radius;
        button.small = true;
    }
    for (int shape = 0; shape < 2; ++shape)
    {
        auto& button = add({{panelX + 96 + static_cast<float>(shape) * 53, y}, {50, 22}}, shape ? "SPHERE" : "CUBE",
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
        auto& button = add({{panelX, y}, {panelWidth, 20}}, format("%-10s %4.0f G", std::string(info.name).c_str(), info.mass * 1000),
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
        auto& button = add({{panelX + static_cast<float>(index % 6) * 33, y + static_cast<float>(index / 6) * 26}, {30, 22}}, "",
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
            add({{panelX + static_cast<float>(i % 3) * (third + 4), y + static_cast<float>(i / 3) * 26}, {third, 22}},
                actions[i].first, actions[i].second).small = true;
        y += 56;
    }

    auto& symmetry = add({{panelX, y}, {panelWidth, 22}}, "COPY LEFT TO RIGHT", [this] {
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

void AircraftEditorScene::buildPartsPanel(float& y)
{
    const auto heading = [&](std::string text) {
        labels_.push_back({{panelX, y}, std::move(text), muted, 1.0f});
        y += 14;
    };
    const auto add = [&](Bounds bounds, std::string label, std::function<void()> action) -> Button& {
        buttons_.push_back({bounds, std::move(label), {}, std::move(action)});
        return buttons_.back();
    };
    heading("TOOLS");
    constexpr float column = (panelWidth - 4) / 2;
    std::size_t slot = 0;
    const auto gridBounds = [&] {
        const Bounds bounds{{panelX + static_cast<float>(slot % 2) * (column + 4), y + static_cast<float>(slot / 2) * 31}, {column, 28}};
        ++slot;
        return bounds;
    };
    for (const auto& info : tools)
    {
        if (info.mode != Mode::parts) continue;
        auto& button = add(gridBounds(), info.label, [this, tool = info.tool] { selectTool(tool); });
        button.icon = static_cast<Icon>(std::ranges::find(toolIcons, info.tool, &std::pair<Tool, int>::first)->second);
        button.hint = info.shortcut;
        button.active = tool_ == info.tool;
    }
    auto& mirror = add(gridBounds(), "MIRROR", [this] { mirror_ = !mirror_; });
    mirror.icon = Icon::mirror;
    mirror.hint = "M";
    mirror.active = mirror_;
    y += static_cast<float>((slot + 1) / 2) * 31 + 8;

    // The library, by kind.
    const auto& layout = blueprint_->layout();
    for (std::size_t kind = 0; kind < static_cast<std::size_t>(ModuleKind::count); ++kind)
    {
        heading(kindNames[kind]);
        for (std::size_t model = 0; model < moduleModels.size(); ++model)
        {
            const auto& info = moduleModels[model];
            if (static_cast<std::size_t>(info.kind) != kind) continue;
            auto& card = add({{panelX, y}, {panelWidth, 32}}, std::string(info.name), [this, model] {
                cancelMove();
                moduleModel_ = static_cast<std::uint8_t>(model);
                if (moduleModels[model].kind == ModuleKind::pilot) moduleOrientation_ = 0;
                selectTool(Tool::module);
            });
            card.card = true;
            card.detail = moduleDetail(info);
            card.swatch = glm::vec4{AirplaneMesh::paintColors[info.color], 1};
            card.active = tool_ == Tool::module && moduleModel_ == model;
            card.enabled = info.kind != ModuleKind::pilot || !layout.pilot() || (moveOrigin_ && moduleModel_ == model);
            y += 35;
        }
        y += 4;
    }
    labels_.push_back({{panelX, y}, "R TURNS   SHIFT CLICK EMBEDS", muted, 1.0f});
    labels_.push_back({{panelX, y + 14}, "RIGHT CLICK REMOVES", muted, 1.0f});
}

void AircraftEditorScene::buildControlsPanel(float& y)
{
    const auto& layout = blueprint_->layout();
    const auto heading = [&](std::string text) {
        labels_.push_back({{panelX, y}, std::move(text), muted, 1.0f});
        y += 14;
    };
    const auto add = [&](Bounds bounds, std::string label, std::function<void()> action) -> Button& {
        buttons_.push_back({bounds, std::move(label), {}, std::move(action)});
        return buttons_.back();
    };
    heading("TOOLS");
    constexpr float column = (panelWidth - 4) / 2;
    std::size_t slot = 0;
    const auto gridBounds = [&] {
        const Bounds bounds{{panelX + static_cast<float>(slot % 2) * (column + 4), y + static_cast<float>(slot / 2) * 31}, {column, 28}};
        ++slot;
        return bounds;
    };
    for (const auto& info : tools)
    {
        if (info.mode != Mode::controls) continue;
        auto& button = add(gridBounds(), info.label, [this, tool = info.tool] { selectTool(tool); });
        button.icon = static_cast<Icon>(std::ranges::find(toolIcons, info.tool, &std::pair<Tool, int>::first)->second);
        button.hint = info.shortcut;
        button.active = tool_ == info.tool;
    }
    auto& test = add(gridBounds(), "TEST", [this] {
        testing_ = !testing_;
        testTime_ = 0;
        message_ = testing_ ? "MOVING EACH CONTROL AXIS IN TURN   P TO STOP" : "";
    });
    test.hint = "P";
    test.active = testing_;
    test.icon = Icon::test;
    auto& mirror = add(gridBounds(), "MIRROR", [this] { mirror_ = !mirror_; });
    mirror.icon = Icon::mirror;
    mirror.hint = "M";
    mirror.active = mirror_;
    y += static_cast<float>((slot + 1) / 2) * 31 + 6;

    heading("GROUPS");
    if (layout.controls.empty())
    {
        labels_.push_back({{panelX, y + 4}, "NO CONTROL GROUPS YET", muted, 1.0f});
        labels_.push_back({{panelX, y + 20}, "+ L/R PAIR MAKES AILERONS", muted, 1.0f});
        labels_.push_back({{panelX, y + 34}, "+ GROUP MAKES AN ELEVATOR", muted, 1.0f});
        y += 52;
    }
    const auto& data = report_ ? *report_ : report();
    for (std::size_t i = 0; i < layout.controls.size(); ++i, y += 48)
    {
        const auto& control = layout.controls[i];
        auto& row = add({{panelX, y}, {panelWidth, 44}}, "", [this, i] {
            selectedControl_ = i;
            renaming_ = false;
            if (tool_ != Tool::pointer && tool_ != Tool::hinge) tool_ = Tool::assign;
            if (tool_ != Tool::pointer) message_ = "DRAG OVER VOXELS TO ADD THEM TO " + blueprint_->layout().controls[i].name;
        });
        row.active = selectedControl_ == i;
        const auto swatch = groupColors[i % groupColors.size()];
        auto name = control.name;
        if (renaming_ && selectedControl_ == i) name += "_";
        labels_.push_back({{panelX + 14, y + 5}, name, selectedControl_ == i ? accent : ink, 1.0f});
        marks_.emplace_back(glm::vec2{panelX + 3, y + 5}, glm::vec4{swatch, 1});
        for (std::size_t axis = 0; axis < 3; ++axis)
        {
            auto& chip = add({{panelX + 6 + static_cast<float>(axis) * 25, y + 22}, {22, 18}}, axisLetters[axis], [this, i, axis] {
                beginEdit();
                auto& group = blueprint_->control(i);
                group.axes[axis] = !group.axes[axis];
                edited();
            });
            chip.active = control.axes[axis];
            chip.small = true;
        }
        auto& invert = add({{panelX + 82, y + 22}, {32, 18}}, "INV", [this, i] {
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
        add({{panelX + 118, y + 22}, {18, 18}}, "-", [deflect] { deflect(-5); }).small = true;
        add({{panelX + 162, y + 22}, {18, 18}}, "+", [deflect] { deflect(5); }).small = true;
        labels_.push_back({{panelX + 140, y + 26}, format("%2.0f", glm::degrees(control.maxDeflection)), ink, 1.0f});
        if (i >= data.controls.size()) continue;
        const auto& report = data.controls[i];
        std::string status = control.hinge ? "MAN" : "AUTO";
        glm::vec4 color = muted;
        const float strongest = std::max({std::abs(report.effect.x), std::abs(report.effect.y), std::abs(report.effect.z)});
        if (!report.voxels) { status = "EMPTY"; color = caution; }
        else if (!report.attached) { status = "LOOSE"; color = danger; }
        else if (!control.axes[0] && !control.axes[1] && !control.axes[2]) { status = "NO AXIS"; color = caution; }
        else
            for (std::size_t axis = 0; axis < 3; ++axis)
                if (control.axes[axis] && std::abs(report.effect[static_cast<int>(axis)]) < std::max(30.0f, 0.15f * strongest))
                {
                    status = std::string("WEAK ") + axisLetters[axis];
                    color = caution;
                }
        labels_.push_back({{panelX + panelWidth - 6 - static_cast<float>(status.size()) * 6.5f, y + 5}, status, color, 1.0f});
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
    y += 28;
}

void AircraftEditorScene::buildLoadoutPanel(float& y)
{
    const auto& loadout = blueprint_->layout().loadout;
    const auto add = [&](Bounds bounds, std::string label, std::function<void()> action) -> Button& {
        buttons_.push_back({bounds, std::move(label), {}, std::move(action)});
        return buttons_.back();
    };
    labels_.push_back({{panelX, y}, "AMMUNITION", muted, 1.0f});
    y += 16;
    constexpr std::array types{AircraftAmmo::light, AircraftAmmo::standard, AircraftAmmo::heavy};
    const float typeWidth = (panelWidth - 8) / 3;
    for (std::size_t i = 0; i < types.size(); ++i)
    {
        const auto type = types[i];
        const auto& preset = aircraftAmmoPresets[static_cast<std::size_t>(type)];
        auto& button = add({{panelX + static_cast<float>(i) * (typeWidth + 4), y}, {typeWidth, 24}}, std::string(preset.label), [this, type] {
            auto selection = blueprint_->layout().loadout;
            selection.ammo = type;
            changeLoadout(selection);
        });
        button.active = type == loadout.ammo;
        button.small = true;
    }
    y += 32;

    const auto amount = [&](int current, int maximum, int step, std::optional<int> AircraftLoadout::* field) {
        const float width = (panelWidth - 20) / 6;
        std::size_t index = 0;
        const auto option = [&](std::string label, std::optional<int> value, bool enabled) {
            auto& button = add({{panelX + static_cast<float>(index++) * (width + 4), y}, {width, 24}}, std::move(label),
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
        y += 30;
    };
    labels_.push_back({{panelX, y}, format("%d / %d ROUNDS", loadoutCapacity_.loadedRounds(loadout),
                                          loadoutCapacity_.maxRounds(loadout.ammo)), ink, 1.05f});
    y += 18;
    amount(loadoutCapacity_.loadedRounds(loadout), loadoutCapacity_.maxRounds(loadout.ammo), 100, &AircraftLoadout::rounds);
    labels_.push_back({{panelX, y + 2}, "AMMO BOXES SET THE SPACE", muted, 1.0f});
    labels_.push_back({{panelX, y + 16}, "LIGHT ROUNDS PACK DENSER", muted, 1.0f});
    y += 40;

    labels_.push_back({{panelX, y}, "FUEL", muted, 1.0f});
    y += 16;
    labels_.push_back({{panelX, y}, format("%d / %d LITERS", loadoutCapacity_.loadedFuel(loadout), loadoutCapacity_.fuelLiters), ink, 1.05f});
    y += 18;
    amount(loadoutCapacity_.loadedFuel(loadout), loadoutCapacity_.fuelLiters, 10, &AircraftLoadout::fuelLiters);
    labels_.push_back({{panelX, y + 2}, "FUEL TANKS SET THE CAPACITY", muted, 1.0f});
    labels_.push_back({{panelX, y + 16}, "EACH LITER WEIGHS 0.8 KG", muted, 1.0f});
}

void AircraftEditorScene::buildInspector(const Layout& placement)
{
    const auto size = placement.size;
    const float x = size.x - rightWidth + 10;
    const float width = rightWidth - 20;
    float y = 62;
    const auto& layout = blueprint_->layout();
    const auto add = [&](Bounds bounds, std::string label, std::function<void()> action) -> Button& {
        buttons_.push_back({bounds, std::move(label), {}, std::move(action)});
        auto& button = buttons_.back();
        button.small = true;
        return button;
    };
    const auto line = [&](std::string text, glm::vec4 color = ink, float scale = 1.0f) {
        labels_.push_back({{x, y}, std::move(text), color, scale});
        y += 16;
    };

    if (mode_ == Mode::parts)
    {
        const auto& data = report_ ? *report_ : report();
        if (tool_ == Tool::module)
        {
            const auto& info = moduleModels[moduleModel_];
            line(moveOrigin_ ? "MOVING" : "PLACING", muted);
            line(std::string(info.name), accent, 1.2f);
            line(moduleDetail(info));
            constexpr std::array<const char*, 3> lengthAxes{"Z", "X", "Y"};
            line(format("LENGTH ALONG %s   R TURNS", lengthAxes[moduleOrientation_]), muted);
            y += 6;
        }
        else if (selectedModule_ && *selectedModule_ < layout.modules.size())
        {
            const auto index = *selectedModule_;
            const auto& module = layout.modules[index];
            line("SELECTED PART", muted);
            line(std::string(module.info().name), accent, 1.2f);
            line(moduleDetail(module.info()));
            const auto extent = module.size();
            line(format("%d X %d X %d CELLS", extent.x, extent.y, extent.z), muted);
            if (module.kind() == ModuleKind::engine) line("POWERS EVERY PROPELLER", muted);
            if (module.kind() == ModuleKind::ammo) line("A HIT SETS OFF THE ROUNDS", muted);
            if (module.kind() == ModuleKind::fuel) line("A HIT LEAKS, MAY CATCH FIRE", muted);
            if (module.kind() == ModuleKind::pilot) line("ANY HIT ENDS THE FLIGHT", muted);
            const float third = (width - 8) / 3;
            add({{x, y}, {third, 24}}, "TURN", [this, index] { turnModule(index); }).enabled = module.kind() != ModuleKind::pilot;
            add({{x + third + 4, y}, {third, 24}}, "MOVE", [this, index] { pickUpModule(index); }).hint = "G";
            add({{x + 2 * (third + 4), y}, {third, 24}}, "DELETE", [this] { deleteSelection(); });
            y += 34;
        }
        else if (selectedPropeller_ && *selectedPropeller_ < layout.propellers.size())
        {
            const auto index = *selectedPropeller_;
            line("SELECTED PART", muted);
            line(format("PROPELLER %zu", index + 1), accent, 1.2f);
            if (index < data.propellers.size())
                line(format("%.0f KW   %.1f KN STATIC", data.propellers[index].power / 1000, data.propellers[index].staticThrust / 1000));
            line("DRAG A RING TO TILT IT", muted);
            const float half = (width - 4) / 2;
            add({{x, y}, {half, 24}}, "REVERSE", [this, index] {
                beginEdit();
                blueprint_->propeller(index).direction *= -1.0f;
                edited();
            }).hint = "R";
            add({{x + half + 4, y}, {half, 24}}, "DELETE", [this] { deleteSelection(); });
            y += 34;
        }
        else if (selectedWheel_ && *selectedWheel_ < layout.wheels.size())
        {
            const auto index = *selectedWheel_;
            const auto& wheel = layout.wheels[index];
            line("SELECTED PART", muted);
            line(format("WHEEL %zu", index + 1), accent, 1.2f);
            line(format("STRUT %.2f M   [ ] CHANGE IT", wheel.strut));
            const auto strut = [this, index](float step) {
                beginEdit();
                auto& mount = blueprint_->wheel(index);
                mount.strut = std::clamp(mount.strut + step, 0.3f, 2.0f);
                edited();
            };
            add({{x, y}, {24, 24}}, "-", [strut] { strut(-0.05f); });
            add({{x + 28, y}, {24, 24}}, "+", [strut] { strut(0.05f); });
            auto& steer = add({{x + 56, y}, {58, 24}}, "STEER", [this, index] {
                beginEdit();
                blueprint_->wheel(index).steerable = !blueprint_->wheel(index).steerable;
                edited();
            });
            steer.active = wheel.steerable;
            auto& brake = add({{x + 118, y}, {58, 24}}, "BRAKE", [this, index] {
                beginEdit();
                blueprint_->wheel(index).brakes = !blueprint_->wheel(index).brakes;
                edited();
            });
            brake.active = wheel.brakes;
            add({{x + 180, y}, {width - 180, 24}}, "DELETE", [this] { deleteSelection(); });
            y += 34;
        }
        else
        {
            line("INSTALLED", muted);
            line(format("%zu ENGINE%s   %zu PROPELLER%s", layout.moduleCount(ModuleKind::engine), layout.moduleCount(ModuleKind::engine) == 1 ? "" : "S",
                        layout.propellers.size(), layout.propellers.size() == 1 ? "" : "S"));
            line(format("%zu TANK%s   %zu AMMO BOX%s", layout.moduleCount(ModuleKind::fuel), layout.moduleCount(ModuleKind::fuel) == 1 ? "" : "S",
                        layout.moduleCount(ModuleKind::ammo), layout.moduleCount(ModuleKind::ammo) == 1 ? "" : "ES"));
            line(format("%zu WHEEL%s   PILOT %s", layout.wheels.size(), layout.wheels.size() == 1 ? "" : "S", layout.pilot() ? "ABOARD" : "MISSING"),
                 layout.pilot() ? ink : caution);
            y += 6;
        }
    }

    labels_.push_back({{x, y + 3}, format("ANALYSIS   PREVIEW AOA %+.0f", previewAlpha_), muted, 1.0f});
    add({{x + width - 52, y}, {24, 18}}, "-", [this] { previewAlpha_ = std::max(previewAlpha_ - 1, -10.0f); });
    add({{x + width - 24, y}, {24, 18}}, "+", [this] { previewAlpha_ = std::min(previewAlpha_ + 1, 20.0f); });
    dataTop_ = y + 26;
}

void AircraftEditorScene::buildViewBar(const Layout& placement)
{
    const auto& viewport = placement.viewport;
    const float y = viewport.position.y + viewport.size.y - viewBarHeight + 4;
    float x = viewport.position.x + 8;
    const auto add = [&](float width, std::string label, std::function<void()> action) -> Button& {
        buttons_.push_back({{{x, y}, {width, 22}}, std::move(label), {}, std::move(action)});
        x += width + 3;
        auto& button = buttons_.back();
        button.small = true;
        return button;
    };
    const std::array<std::pair<const char*, View>, 3> views{{{"PAINT", View::paint}, {"BLOCKS", View::blocks}, {"GROUPS", View::groups}}};
    for (const auto& [label, view] : views)
        add(48, label, [this, view = view] {
            view_ = view;
            meshesDirty_ = true;
        }).active = view_ == view;
    x += 6;
    auto& overlay = add(60, "OVERLAY", [this] { overlay_ = !overlay_; });
    overlay.active = overlay_;
    x += 6;
    add(42, "NO CUT", [this] {
        cutAxis_.reset();
        meshesDirty_ = true;
    }).active = !cutAxis_;
    for (int axis = 0; axis < 3; ++axis)
        add(42, std::string("CUT ") + cutNames[static_cast<std::size_t>(axis)], [this, axis] {
            if (cutAxis_ != axis) cutLayer_ = AircraftBlueprint::size[axis] / 2 - 1;
            cutAxis_ = axis;
            meshesDirty_ = true;
            message_ = "THE CUT HIDES EVERYTHING BEYOND IT   , AND . MOVE IT";
        }).active = cutAxis_ == axis;
    for (const auto& [label, step] : {std::pair{"<", -1}, std::pair{">", 1}})
        add(20, label, [this, step = step] {
            if (!cutAxis_) return;
            cutLayer_ = std::clamp(cutLayer_ + step, 0, AircraftBlueprint::size[*cutAxis_] - 1);
            meshesDirty_ = true;
        }).enabled = cutAxis_.has_value();
    x += 6;
    const std::array<std::tuple<const char*, float, float>, 3> cameras{{
        {"TOP", glm::pi<float>(), 1.50f}, {"FRONT", 0.0f, 0.04f}, {"SIDE", glm::half_pi<float>(), 0.04f}}};
    for (const auto& [label, azimuth, elevation] : cameras)
        add(40, label, [this, azimuth = azimuth, elevation = elevation] { frameCamera(azimuth, elevation); });
}

void AircraftEditorScene::buildEngineChooser(const Layout& placement)
{
    const auto corner = (placement.size - chooserSize) * 0.5f;
    const float width = (chooserSize.x - 36) / 2;
    std::size_t slot = 0;
    for (std::size_t model = 0; model < moduleModels.size(); ++model)
    {
        const auto& info = moduleModels[model];
        if (info.kind != ModuleKind::engine) continue;
        const glm::vec2 at = corner + glm::vec2{16 + static_cast<float>(slot % 2) * (width + 4), 64 + static_cast<float>(slot / 2) * 52};
        auto& card = buttons_.emplace_back(Button{{at, {width, 46}}, std::string(info.name), {},
                                                  [this, model] { startDesign(static_cast<std::uint8_t>(model)); }});
        card.card = true;
        card.detail = moduleDetail(info);
        card.swatch = glm::vec4{AirplaneMesh::paintColors[info.color], 1};
        ++slot;
    }
    const float y = corner.y + 64 + static_cast<float>((slot + 1) / 2) * 52 + 8;
    buttons_.push_back({{{corner.x + 16, y}, {width, 28}}, "GLIDER", {}, [this] { startDesign(std::nullopt); }});
    buttons_.push_back({{{corner.x + 20 + width, y}, {width, 28}}, "CANCEL", {}, [this] { choosingEngine_ = false; }});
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
    if (button.card)
    {
        canvas.rectangle(p + glm::vec2{4, 4}, {5, size.y - 8}, button.swatch);
        canvas.text(p + glm::vec2{14, 4}, button.label, 1.0f, color);
        canvas.text(p + glm::vec2{14, size.y - 14}, button.detail, 1.0f, button.enabled ? muted : disabled);
        return;
    }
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
        case Icon::line: line({1, 13}, {13, 1}); circle({1.5f, 12.5f}, 1.5f); circle({12.5f, 1.5f}, 1.5f); break;
        case Icon::box: rect({1, 4}, {10, 13}); line({1, 4}, {4, 1}); line({10, 4}, {13, 1}); line({4, 1}, {13, 1}); line({13, 1}, {13, 10}); line({10, 13}, {13, 10}); break;
        case Icon::fill: line({2, 6}, {7, 1}); line({7, 1}, {12, 6}); line({12, 6}, {7, 11}); line({7, 11}, {2, 6}); line({12, 9}, {12, 13}); break;
        case Icon::select: for (float i = 1; i < 13; i += 4) { line({i, 1}, {i + 2, 1}); line({i, 13}, {i + 2, 13}); line({1, i}, {1, i + 2}); line({13, i}, {13, i + 2}); } break;
        case Icon::pointer: line({2, 1}, {2, 12}); line({2, 12}, {5, 9}); line({5, 9}, {9, 13}); line({5, 9}, {9, 8}); line({9, 8}, {2, 1}); break;
        case Icon::propeller: circle({7, 7}, 1.6f); line({7, 5}, {5, 0}); line({7, 5}, {9, 0}); line({7, 9}, {5, 14}); line({7, 9}, {9, 14}); break;
        case Icon::wheel: circle({7, 8}, 5); circle({7, 8}, 1.4f); break;
        case Icon::assign: line({1, 10}, {9, 10}); line({9, 10}, {13, 5}); circle({9, 10}, 1.5f); break;
        case Icon::hinge: circle({7, 7}, 2); line({1, 4}, {4, 6}); line({1, 10}, {4, 8}); line({10, 6}, {13, 4}); line({10, 8}, {13, 10}); break;
        case Icon::mirror: line({7, 1}, {7, 13}); line({5, 3}, {1, 10}); line({1, 10}, {5, 10}); line({9, 3}, {13, 10}); line({13, 10}, {9, 10}); break;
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
