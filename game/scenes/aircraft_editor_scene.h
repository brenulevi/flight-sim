#pragma once

#include <memory>
#include <optional>
#include <string_view>

#include "editor/aircraft_workshop_types.h"
#include "scene/scene.h"

class AircraftBlueprint;
class AircraftWorkshop;
struct AircraftReport;

// The aircraft workshop, in four modes:
//  - Structure: build the airframe voxel by voxel with brushes, lines, boxes, flood fill
//    and a box selection that moves, copies, flips, hollows or deletes what it holds.
//  - Parts: place prefab engines, fuel tanks, ammunition boxes and the pilot, and mount
//    propellers and wheels. Every part can be selected, moved, turned and removed.
//  - Controls: mark control groups and assign them to pitch, roll and yaw.
//  - Loadout: choose the ammunition and how much of it and of the fuel to carry.
// The inspector on the right shows the selected part and the figures the analysis derives
// from the design. A section cut hides everything beyond a plane to reach the interior.
class AircraftEditorScene final : public Scene
{
public:
    using Mode = workshop::Mode;
    using Tool = workshop::Tool;
    using View = workshop::View;

    explicit AircraftEditorScene(std::shared_ptr<AircraftBlueprint> blueprint);
    ~AircraftEditorScene() override;
    void update(const SceneUpdate& frame) override;
    std::string status() const override { return "MineFlight | Aircraft Workshop"; }

    Mode mode() const;
    Tool tool() const;
    const AircraftReport& report() const;
    std::optional<std::size_t> selectedControl() const;
    std::optional<std::size_t> selectedModule() const;
    std::optional<std::size_t> selectedPropeller() const;
    std::size_t undoDepth() const;
    const std::string& message() const;
    bool choosingEngine() const;
    // Center of the button with this label (the nth when several share it) in design units,
    // or nothing when it is missing or disabled. The design space is 1100 x 700 scaled to fit.
    std::optional<glm::vec2> buttonCenter(std::string_view label, std::size_t nth = 0) const;

private:
    std::unique_ptr<AircraftWorkshop> workshop_;
};
