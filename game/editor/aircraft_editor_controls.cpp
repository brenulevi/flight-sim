#include "aircraft_workshop.h"

#include <algorithm>
#include <cmath>

#include "aircraft_editor_style.h"

using namespace workshop;

void AircraftWorkshop::buildControlsPanel(float y)
{
    const auto& layout = blueprint_->layout();
    const auto heading = [&](std::string text) {
        labels_.push_back({{panelX, y}, std::move(text), muted, 1.0f});
        y += 14;
    };
    buildToolBar(y);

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
        auto& row = addButton({{panelX, y}, {panelWidth, 44}}, "", [this, i] {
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
            auto& chip = addButton({{panelX + 6 + static_cast<float>(axis) * 25, y + 22}, {22, 18}}, axisLetters[axis], [this, i, axis] {
                beginEdit();
                auto& group = blueprint_->control(i);
                group.axes[axis] = !group.axes[axis];
                edited();
            });
            chip.active = control.axes[axis];
            chip.small = true;
        }
        auto& invert = addButton({{panelX + 82, y + 22}, {32, 18}}, "INV", [this, i] {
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
        addButton({{panelX + 118, y + 22}, {18, 18}}, "-", [deflect] { deflect(-5); }).small = true;
        addButton({{panelX + 162, y + 22}, {18, 18}}, "+", [deflect] { deflect(5); }).small = true;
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
    auto& group = addButton({{panelX, y}, {(panelWidth - 4) / 2, 24}}, "+ GROUP", [this] { addControl(false); });
    group.small = true;
    group.enabled = layout.controls.size() < AircraftLayout::maxControls;
    auto& pair = addButton({{panelX + (panelWidth + 4) / 2, y}, {(panelWidth - 4) / 2, 24}}, "+ L/R PAIR", [this] { addControl(true); });
    pair.small = true;
    pair.enabled = layout.controls.size() + 2 <= AircraftLayout::maxControls;
    y += 28;
    const float third = (panelWidth - 8) / 3;
    auto& rename = addButton({{panelX, y}, {third, 24}}, renaming_ ? "DONE" : "RENAME", [this] {
        renaming_ = !renaming_;
        renameRecorded_ = false;
        message_ = renaming_ ? "TYPE A NAME   L AND R PREFIXES PAIR MIRRORED GROUPS   ENTER TO FINISH" : "";
    });
    rename.enabled = selectedControl_.has_value();
    rename.active = renaming_;
    rename.small = true;
    auto& hinge = addButton({{panelX + third + 4, y}, {third, 24}}, "AUTO HINGE", [this] {
        beginEdit();
        blueprint_->control(*selectedControl_).hinge.reset();
        edited();
        message_ = "HINGE FITTED TO THE EDGE SHARED WITH THE FRAME";
    });
    hinge.enabled = selectedControl_ && *selectedControl_ < layout.controls.size() && layout.controls[*selectedControl_].hinge.has_value();
    hinge.small = true;
    auto& remove = addButton({{panelX + 2 * (third + 4), y}, {third, 24}}, "DELETE", [this] { deleteSelection(); });
    remove.enabled = selectedControl_.has_value();
    remove.small = true;
    y += 28;
}

void AircraftWorkshop::addControl(bool pair)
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
