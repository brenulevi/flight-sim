#include "aircraft_workshop.h"

#include "aircraft_editor_style.h"
#include "flight/aircraft_structure.h"

using namespace workshop;

void AircraftWorkshop::selectTool(Tool tool)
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
    if (tool == Tool::propeller || tool == Tool::wheel || tool == Tool::module || tool == Tool::pylon)
    {
        selectedModule_.reset();
        selectedPropeller_.reset();
        selectedWheel_.reset();
    }
    if (tool == Tool::pointer) report();
}

void AircraftWorkshop::deleteSelection()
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

void AircraftWorkshop::useTool(const Hover& hover, bool left, bool right, bool shift)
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
    case Tool::pylon:
    {
        const auto installed = std::ranges::find(layout.pylons, cell, &PylonMount::cell);
        if (right && installed != layout.pylons.end())
        {
            const auto index = static_cast<std::size_t>(installed - layout.pylons.begin());
            beginEdit();
            finish(blueprint_->removePylon(index), "PYLON REMOVED", "");
            return;
        }
        if (!left) return;
        if (hover.normal.y >= -0.5f || !blueprint_->canAddPylon(cell))
        {
            message_ = layout.pylons.size() >= AircraftLayout::maxPylons ? "AT MOST 8 PYLONS" : "USE AN OPEN UNDERSIDE FACE ON A FIXED VOXEL";
            return;
        }
        beginEdit();
        const bool added = blueprint_->addPylon({cell});
        if (added && mirror_)
            if (const auto twin = mirrored(cell)) blueprint_->addPylon({*twin});
        finish(added, "PYLON MOUNTED   CHOOSE BOMBS IN LOADOUT", "");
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
