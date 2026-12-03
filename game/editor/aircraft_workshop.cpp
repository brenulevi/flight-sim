#include "aircraft_workshop.h"

#include <algorithm>
#include <cctype>
#include <cmath>

#include <glm/gtc/constants.hpp>

#include "aircraft_editor_style.h"
#include "flight/aircraft_structure.h"
#include "rendering/perspective_camera.h"

using namespace workshop;

namespace
{
    bool down(const Input& input, int a, int b) { return input.key(a).down || input.key(b).down; }
}

AircraftWorkshop::AircraftWorkshop(std::shared_ptr<AircraftBlueprint> blueprint, PerspectiveCamera& camera)
    : camera_(camera), blueprint_(std::move(blueprint)),
      azimuth_(initialAzimuth), elevation_(initialElevation), distance_(initialDistance)
{
    initializeViewport();
    refreshReport();
    updateCamera();
    message_ = "STRUCTURE BUILDS THE AIRFRAME   PARTS ADDS ENGINES, TANKS, AMMO AND THE PILOT   ENTER TO TEST FLY";
}

AircraftWorkshop::~AircraftWorkshop() = default;

const AircraftReport& AircraftWorkshop::report() const
{
    if (!report_ || reportDirty_) refreshReport();
    return *report_;
}

void AircraftWorkshop::refreshReport() const
{
    structure_ = std::make_unique<AircraftStructure>(blueprint_.get());
    report_ = std::make_unique<AircraftReport>(analyzeAircraft(*blueprint_, *structure_));
    reportDirty_ = false;
}

void AircraftWorkshop::setMode(Mode mode)
{
    if (mode != mode_) cancelMove();
    mode_ = mode;
    renaming_ = false;
    testing_ = false;
    selectTool(mode == Mode::structure ? Tool::place : mode == Mode::controls && blueprint_->layout().controls.empty() ? Tool::assign : Tool::pointer);
    if (mode == Mode::loadout) message_ = "PICK THE AMMUNITION AND HOW MUCH AMMO AND FUEL TO CARRY   PARTS SET THE CAPACITY";
    if (mode == Mode::parts && !blueprint_->layout().pilot()) message_ = "PICK A PART FROM THE LIBRARY   EVERY AIRCRAFT NEEDS A PILOT";
}

void AircraftWorkshop::handleKeys(const Input& input, bool shift, bool control)
{
    const auto pressed = [&](int key) { return input.key(key).pressed; };
    if (choosingEngine_)
    {
        if (pressed(GLFW_KEY_ESCAPE)) choosingEngine_ = false;
        return;
    }
    if (control)
    {
        if (pressed(GLFW_KEY_Z)) shift ? redo() : undo();
        if (pressed(GLFW_KEY_Y)) redo();
        if (pressed(GLFW_KEY_S))
        {
            try
            {
                blueprint_->save(blueprintFile);
                message_ = "SAVED AIRCRAFT.WINGS";
            }
            catch (const std::exception&) { message_ = "COULD NOT SAVE AIRCRAFT.WINGS"; }
        }
        if (pressed(GLFW_KEY_O))
        {
            try { replaceDesign(AircraftBlueprint::load(blueprintFile), "LOADED AIRCRAFT.WINGS"); }
            catch (const std::exception&) { message_ = "AIRCRAFT.WINGS MISSING OR INVALID"; }
        }
    }
    // Arrows and Page Up/Down move the selection; Ctrl copies it instead.
    if (mode_ == Mode::structure && selection_)
        for (const auto& [key, step] : {std::pair{GLFW_KEY_LEFT, glm::ivec3{-1, 0, 0}}, std::pair{GLFW_KEY_RIGHT, glm::ivec3{1, 0, 0}},
                                        std::pair{GLFW_KEY_UP, glm::ivec3{0, 0, -1}}, std::pair{GLFW_KEY_DOWN, glm::ivec3{0, 0, 1}},
                                        std::pair{GLFW_KEY_PAGE_UP, glm::ivec3{0, 1, 0}}, std::pair{GLFW_KEY_PAGE_DOWN, glm::ivec3{0, -1, 0}}})
            if (pressed(key)) moveSelection(step, control);
    if (control) return;

    for (const auto& info : tools)
        if (info.mode == mode_ && pressed(info.key)) selectTool(info.tool);
    if (pressed(GLFW_KEY_TAB)) setMode(static_cast<Mode>((static_cast<int>(mode_) + (shift ? 3 : 1)) % 4));
    if (pressed(GLFW_KEY_M)) mirror_ = !mirror_;
    if (pressed(GLFW_KEY_X))
    {
        view_ = static_cast<View>((static_cast<int>(view_) + 1) % 3);
        meshesDirty_ = true;
    }
    if (pressed(GLFW_KEY_O)) overlay_ = !overlay_;
    if (pressed(GLFW_KEY_K))
    {
        cutAxis_ = !cutAxis_ ? std::optional{0} : *cutAxis_ == 2 ? std::nullopt : std::optional{*cutAxis_ + 1};
        if (cutAxis_) cutLayer_ = AircraftBlueprint::size[*cutAxis_] / 2 - 1;
        meshesDirty_ = true;
    }
    if (cutAxis_)
        for (const auto& [key, step] : {std::pair{GLFW_KEY_COMMA, -1}, std::pair{GLFW_KEY_PERIOD, 1}})
            if (pressed(key))
            {
                cutLayer_ = std::clamp(cutLayer_ + step, 0, AircraftBlueprint::size[*cutAxis_] - 1);
                meshesDirty_ = true;
            }
    if (mode_ == Mode::controls && pressed(GLFW_KEY_P))
    {
        testing_ = !testing_;
        testTime_ = 0;
        message_ = testing_ ? "MOVING EACH CONTROL AXIS IN TURN   P TO STOP" : "";
    }
    if (mode_ == Mode::structure)
    {
        for (std::size_t i = 0; i < buildBlocks.size(); ++i)
            if (pressed(GLFW_KEY_1 + static_cast<int>(i))) block_ = buildBlocks[i];
        if (pressed(GLFW_KEY_LEFT_BRACKET)) brushRadius_ = std::max(brushRadius_ - 1, 0);
        if (pressed(GLFW_KEY_RIGHT_BRACKET)) brushRadius_ = std::min(brushRadius_ + 1, 2);
    }
    if (pressed(GLFW_KEY_7)) frameCamera(glm::pi<float>(), 1.50f);
    if (pressed(GLFW_KEY_8)) frameCamera(0.0f, 0.04f);
    if (pressed(GLFW_KEY_9)) frameCamera(glm::half_pi<float>(), 0.04f);
    if (pressed(GLFW_KEY_HOME)) frameCamera(initialAzimuth, initialElevation);

    const auto& layout = blueprint_->layout();
    if (mode_ == Mode::parts)
    {
        if (pressed(GLFW_KEY_R))
        {
            if (tool_ == Tool::module)
            {
                if (moduleModels[moduleModel_].kind != ModuleKind::pilot) moduleOrientation_ = static_cast<std::uint8_t>((moduleOrientation_ + 1) % 3);
                constexpr std::array<const char*, 3> lengthAxes{"Z", "X", "Y"};
                message_ = format("%s RUNS ALONG %s", std::string(moduleModels[moduleModel_].name).c_str(), lengthAxes[moduleOrientation_]);
            }
            else if (selectedModule_ && *selectedModule_ < layout.modules.size()) turnModule(*selectedModule_);
            else if (selectedPropeller_ && *selectedPropeller_ < layout.propellers.size())
            {
                beginEdit();
                blueprint_->propeller(*selectedPropeller_).direction *= -1.0f;
                edited();
                message_ = "THRUST REVERSED";
            }
        }
        const bool wheel = selectedWheel_ && *selectedWheel_ < layout.wheels.size();
        if (wheel && pressed(GLFW_KEY_S))
        {
            beginEdit();
            blueprint_->wheel(*selectedWheel_).steerable = !blueprint_->wheel(*selectedWheel_).steerable;
            edited();
            message_ = blueprint_->layout().wheels[*selectedWheel_].steerable ? "WHEEL STEERS" : "WHEEL FIXED";
        }
        for (const auto& [key, step] : {std::pair{GLFW_KEY_LEFT_BRACKET, -0.05f}, std::pair{GLFW_KEY_RIGHT_BRACKET, 0.05f}})
            if (wheel && pressed(key))
            {
                beginEdit();
                auto& mount = blueprint_->wheel(*selectedWheel_);
                mount.strut = std::clamp(mount.strut + step, 0.3f, 2.0f);
                edited();
            }
        if (selectedModule_ && *selectedModule_ < layout.modules.size() && pressed(GLFW_KEY_G)) pickUpModule(*selectedModule_);
    }
    if (pressed(GLFW_KEY_DELETE)) deleteSelection();
    if (pressed(GLFW_KEY_ESCAPE))
    {
        if (moveOrigin_)
        {
            cancelMove();
            message_ = "MOVE CANCELED";
        }
        else if (tool_ == Tool::module) selectTool(Tool::pointer);
        boxStart_.reset();
        lineStart_.reset();
        hingeStart_.reset();
        selectStart_.reset();
        testing_ = false;
        confirmNew_ = false;
    }
    if (pressed(GLFW_KEY_ENTER) || pressed(GLFW_KEY_KP_ENTER))
    {
        if (report().flightReady) requestedFlight_ = true;
        else message_ = report().warnings.empty() ? "THE DESIGN IS NOT READY" : report().warnings.front();
    }
}

AircraftWorkshop::Action AircraftWorkshop::update(const Input& input, glm::vec2 windowSize, float deltaSeconds)
{
    if (windowSize.x <= 0 || windowSize.y <= 0) return Action::none;
    placement_ = layout(windowSize);
    const auto cursor = glm::vec2(input.cursorPosition());
    const auto previousPointer = pointer_;
    pointer_ = cursor / placement_.scale;
    const auto left = input.mouseButton(GLFW_MOUSE_BUTTON_LEFT);
    const auto right = input.mouseButton(GLFW_MOUSE_BUTTON_RIGHT);
    const auto middle = input.mouseButton(GLFW_MOUSE_BUTTON_MIDDLE);
    const bool shift = down(input, GLFW_KEY_LEFT_SHIFT, GLFW_KEY_RIGHT_SHIFT);
    const bool control = down(input, GLFW_KEY_LEFT_CONTROL, GLFW_KEY_RIGHT_CONTROL);
    const bool alt = down(input, GLFW_KEY_LEFT_ALT, GLFW_KEY_RIGHT_ALT);
    if (rotationDrag_)
    {
        updateRotation(!left.down, input.key(GLFW_KEY_ESCAPE).pressed, shift);
        if (meshesDirty_) rebuildMeshes();
        if (reportDirty_) refreshReport();
        buildButtons(placement_);
        return Action::none;
    }
    sinceEdit_ += deltaSeconds;
    if (testing_) testTime_ += deltaSeconds;
    requestedFlight_ = false;

    if (renaming_ && selectedControl_ && *selectedControl_ < blueprint_->layout().controls.size())
    {
        auto name = blueprint_->layout().controls[*selectedControl_].name;
        const auto before = name;
        for (const char32_t c : input.text())
            if (c < 128 && name.size() < 14 && (std::isalnum(static_cast<int>(c)) || c == ' ' || c == '-'))
                name.push_back(static_cast<char>(std::toupper(static_cast<int>(c))));
        if (input.key(GLFW_KEY_BACKSPACE).pressed && !name.empty()) name.pop_back();
        if (name != before)
        {
            // One undo step per rename.
            if (!renameRecorded_) beginEdit();
            renameRecorded_ = true;
            blueprint_->control(*selectedControl_).name = name;
            edited();
        }
        if (input.key(GLFW_KEY_ENTER).pressed || input.key(GLFW_KEY_ESCAPE).pressed) renaming_ = false;
    }
    else
    {
        renaming_ = false;
        renameRecorded_ = false;
        handleKeys(input, shift, control);
    }
    if (input.key(GLFW_KEY_F6).pressed)
    {
        cancelMove();
        return Action::returnToFlight;
    }

    buildButtons(placement_);
    bool consumed = false;
    if (left.pressed)
    {
        const bool confirming = confirmNew_;
        const std::size_t first = choosingEngine_ ? modalStart_ : 0;
        for (auto i = buttons_.size(); i-- > first;)
        {
            auto& button = buttons_[i];
            if (button.enabled && button.bounds.contains(pointer_))
            {
                const auto action = button.action;
                action();
                consumed = true;
                break;
            }
        }
        // Any other click cancels a pending NEW.
        if (confirming && confirmNew_) confirmNew_ = false;
    }
    if (requestedFlight_)
    {
        cancelMove();
        return Action::testFlight;
    }

    const bool inView = !choosingEngine_ && placement_.viewport.contains(pointer_);
    const float scroll = inView ? static_cast<float>(input.scrollDelta().y) : 0.0f;
    distance_ = std::clamp(distance_ * std::exp(-scroll * 0.14f), 1.3f, 40.0f);
    if (middle.pressed && inView) orbiting_ = true;
    if (!middle.down) orbiting_ = false;
    const auto delta = pointer_ - previousPointer;
    if (orbiting_ && !middle.pressed)
    {
        if (shift)
        {
            const auto& view = camera_.view();
            const glm::vec3 rightAxis{view[0][0], view[1][0], view[2][0]};
            const glm::vec3 upAxis{view[0][1], view[1][1], view[2][1]};
            focus_ += (-rightAxis * delta.x + upAxis * delta.y) * (distance_ * 0.0015f);
            focus_ = glm::clamp(focus_, glm::vec3{-8, -3, -8}, glm::vec3{8, 3, 8});
        }
        else
        {
            azimuth_ = std::remainder(azimuth_ - delta.x * 0.008f, glm::two_pi<float>());
            elevation_ = std::clamp(elevation_ + delta.y * 0.008f, -1.50f, 1.50f);
        }
    }
    updateCamera();

    hover_.reset();
    preview_.clear();
    placement3d_.reset();
    if (!left.down && !right.down) stroke_.reset();
    if (!orbiting_ && !consumed && left.pressed && inView)
    {
        consumed = snapViewAxis(placement_);
        if (!consumed && tool_ == Tool::pointer && mode_ != Mode::structure)
        {
            if (!testing_) rotationDrag_ = pickRotationHandle(placement_);
            if (!testing_ && !rotationDrag_) selectPart(windowSize, cursor);
            consumed = true;
        }
    }
    const bool interactive = !testing_ && tool_ != Tool::pointer && mode_ != Mode::loadout;
    if (interactive && !orbiting_ && !consumed && inView)
    {
        hover_ = pick(windowSize, cursor);
        if ((left.pressed || right.pressed) && hover_)
        {
            if (alt && left.pressed && mode_ == Mode::structure)
            {
                const auto value = blueprint_->voxel(hover_->cell);
                if (!moduleVoxel(value)) block_ = voxelBlock(value);
                color_ = voxelColor(value);
                message_ = "PICKED " + std::string(voxelInfo(value).name) + " AND ITS COLOR";
            }
            else useTool(*hover_, left.pressed, right.pressed, shift);
        }
        else if (stroke_ && (left.down || right.down))
        {
            if (tool_ == Tool::place || tool_ == Tool::erase)
            {
                if (const auto cell = planeCell(windowSize, cursor, *stroke_))
                {
                    const bool changed = stroke_->erase ? eraseStamp(*cell) : placeStamp(*cell, stroke_->group);
                    if (changed) edited();
                }
            }
            else if (hover_ && tool_ == Tool::paint && paintStamp(hover_->cell, shift)) edited();
            else if (hover_ && tool_ == Tool::assign && selectedControl_ &&
                     assign(hover_->cell, stroke_->erase ? 0 : static_cast<std::uint8_t>(*selectedControl_ + 1))) edited();
        }
        if (hover_ && !stroke_ && (tool_ == Tool::place || tool_ == Tool::erase || tool_ == Tool::paint))
        {
            const bool removing = tool_ == Tool::erase || (tool_ == Tool::place && right.down);
            const auto target = removing || tool_ == Tool::paint ? hover_->cell : hover_->cell + glm::ivec3(hover_->normal);
            const auto group = blueprint_->group(hover_->cell);
            for (const auto cell : stamp(target))
            {
                const auto value = blueprint_->inBounds(cell) ? blueprint_->voxel(cell) : std::uint8_t{0};
                if (!blueprint_->inBounds(cell) || moduleVoxel(value) || (tool_ == Tool::place && !removing) == (value != 0)) continue;
                preview_.emplace_back(cell, group);
                if (mirror_)
                    if (const auto mirror = mirrored(cell))
                        preview_.emplace_back(*mirror, tool_ == Tool::place && !removing ? mirrorGroup(group, false) : blueprint_->group(*mirror));
            }
            previewErase_ = removing;
        }
        if (hover_ && lineStart_)
        {
            const auto end = lineErase_ ? hover_->cell : hover_->cell + glm::ivec3(hover_->normal);
            for (const auto cell : lineCells(*lineStart_, end)) preview_.emplace_back(cell, 0);
            previewErase_ = lineErase_;
        }
        if (hover_ && tool_ == Tool::module) placement3d_ = modulePlacement(*hover_, shift);
    }
    if (!left.down && !right.down) pending_.reset();

    const auto& layout = blueprint_->layout();
    if (selectedControl_ && *selectedControl_ >= layout.controls.size()) selectedControl_.reset();
    if (selectedModule_ && *selectedModule_ >= layout.modules.size()) selectedModule_.reset();
    if (selectedPropeller_ && *selectedPropeller_ >= layout.propellers.size()) selectedPropeller_.reset();
    if (selectedWheel_ && *selectedWheel_ >= layout.wheels.size()) selectedWheel_.reset();
    if (meshesDirty_) rebuildMeshes();
    if (reportDirty_ && !stroke_ && sinceEdit_ > 0.2f) refreshReport();
    buildButtons(placement_);
    return Action::none;
}
