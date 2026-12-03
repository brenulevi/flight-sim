#include "aircraft_workshop.h"

#include "aircraft_editor_style.h"

using namespace workshop;

namespace
{
    constexpr std::size_t undoLimit = 80;
}

void AircraftWorkshop::beginEdit()
{
    pending_ = blueprint_->snapshot();
}

void AircraftWorkshop::edited()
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

void AircraftWorkshop::undo()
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

void AircraftWorkshop::redo()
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

void AircraftWorkshop::replaceDesign(AircraftBlueprint design, std::string message)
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

void AircraftWorkshop::startDesign(std::optional<std::uint8_t> engine)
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
