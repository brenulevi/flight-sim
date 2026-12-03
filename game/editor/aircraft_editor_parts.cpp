#include "aircraft_workshop.h"

#include "aircraft_editor_style.h"
#include "flight/airplane_mesh.h"

using namespace workshop;

void AircraftWorkshop::buildPartsPanel(float y)
{
    buildToolBar(y);
    const auto heading = [&](std::string text) {
        labels_.push_back({{panelX, y}, std::move(text), muted, 1.0f});
        y += 14;
    };

    // The library, by kind.
    const auto& layout = blueprint_->layout();
    for (std::size_t kind = 0; kind < static_cast<std::size_t>(ModuleKind::count); ++kind)
    {
        heading(kindNames[kind]);
        for (std::size_t model = 0; model < moduleModels.size(); ++model)
        {
            const auto& info = moduleModels[model];
            if (static_cast<std::size_t>(info.kind) != kind) continue;
            auto& card = addButton({{panelX, y}, {panelWidth, 32}}, std::string(info.name), [this, model] {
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

std::optional<AircraftWorkshop::Placement> AircraftWorkshop::modulePlacement(const Hover& hover, bool embed) const
{
    ModuleMount module{moduleModel_, glm::ivec3{0}, moduleOrientation_, moveOrigin_ && movingSolidEngine_};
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
            if (normal[axis] == 0) continue;
            // Seat a recessed engine face directly against the clicked voxel.
            auto contact = size / 2;
            contact[axis] = normal[axis] > 0 ? 0 : size[axis] - 1;
            for (int depth = 0; depth < size[axis]; ++depth, contact[axis] += normal[axis])
                if (module.voxel(contact))
                {
                    low[axis] -= depth * normal[axis];
                    break;
                }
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
        candidate->forEachVoxel([&](glm::ivec3 cell, std::uint8_t) {
            const auto value = blueprint_->voxel(cell);
            if (!value) return;
            if (moduleVoxel(value) || blueprint_->group(cell)) result.blocked = true;
            else result.replaces = true;
        });
    }
    return result;
}

bool AircraftWorkshop::placeModule(const Placement& placement)
{
    if (placement.blocked) return false;
    for (const auto& module : {std::optional{placement.module}, placement.mirror})
    {
        if (!module) continue;
        module->forEachVoxel([&](glm::ivec3 cell, std::uint8_t) { blueprint_->setVoxel(cell, 0); });
        if (!blueprint_->addModule(*module)) return false;
    }
    return true;
}

void AircraftWorkshop::pickUpModule(std::size_t index)
{
    if (moveOrigin_ || index >= blueprint_->layout().modules.size()) return;
    const auto module = blueprint_->layout().modules[index];
    moveOrigin_ = blueprint_->snapshot();
    blueprint_->removeModule(index);
    moduleModel_ = module.model;
    moduleOrientation_ = module.orientation;
    movingSolidEngine_ = module.solidEngine;
    selectedModule_.reset();
    meshesDirty_ = reportDirty_ = true;
    tool_ = Tool::module;
    message_ = "MOVING " + std::string(module.info().name) + "   CLICK TO DROP IT   SHIFT EMBEDS   R TURNS   ESC CANCELS";
}

void AircraftWorkshop::cancelMove()
{
    if (!moveOrigin_) return;
    blueprint_->restore(*moveOrigin_);
    moveOrigin_.reset();
    meshesDirty_ = reportDirty_ = true;
    tool_ = Tool::pointer;
}

void AircraftWorkshop::turnModule(std::size_t index)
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
