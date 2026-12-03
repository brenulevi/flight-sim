#pragma once

#include <array>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "flight/aircraft_analysis.h"
#include "flight/aircraft_blueprint.h"
#include "aircraft_workshop_types.h"
#include "rendering/render_queue.h"
#include "ui/ui_controls.h"

class AircraftStructure;
class Input;
class PerspectiveCamera;
class UiCanvas;
struct RenderView;

class AircraftWorkshop
{
public:
    using Mode = workshop::Mode;
    using Tool = workshop::Tool;
    enum class Action { none, returnToFlight, testFlight };

    AircraftWorkshop(std::shared_ptr<AircraftBlueprint> blueprint, PerspectiveCamera& camera);
    ~AircraftWorkshop();

    Action update(const Input& input, glm::vec2 windowSize, float deltaSeconds);
    void submitWorkshop(RenderQueue& queue) const;
    void draw(UiCanvas& canvas, const RenderView& view) const;

    Mode mode() const { return mode_; }
    Tool tool() const { return tool_; }
    const AircraftReport& report() const;
    std::optional<std::size_t> selectedControl() const { return selectedControl_; }
    std::optional<std::size_t> selectedModule() const { return selectedModule_; }
    std::optional<std::size_t> selectedPropeller() const { return selectedPropeller_; }
    std::size_t undoDepth() const { return undo_.size(); }
    const std::string& message() const { return message_; }
    bool choosingEngine() const { return choosingEngine_; }
    // Center of the button with this label (the nth when several share it) in design units,
    // or nothing when it is missing or disabled. The design space is 1100 x 700 scaled to fit.
    std::optional<glm::vec2> buttonCenter(std::string_view label, std::size_t nth = 0) const;

private:
    using Bounds = UiRect;
    enum class Icon
    {
        none, place, erase, paint, line, box, fill, select, pointer, propeller, wheel, assign, hinge, mirror, test
    };
    struct Button
    {
        Bounds bounds;
        std::string label;
        std::string hint;
        std::function<void()> action;
        Icon icon = Icon::none;
        glm::vec4 swatch{0};
        bool active = false;
        bool enabled = true;
        bool primary = false;
        bool small = false;
        bool card = false; // Library entry: label over a detail line.
        std::string detail;
    };
    struct Label
    {
        glm::vec2 at;
        std::string text;
        glm::vec4 color;
        float scale = 1.0f;
    };
    struct Hover
    {
        glm::ivec3 cell;
        glm::vec3 normal;
    };
    struct Stroke
    {
        bool erase = false;
        int axis = 1;
        int layer = 0;
        std::uint8_t group = 0;
    };
    struct Layout
    {
        float scale;
        glm::vec2 size;
        Bounds viewport;
    };
    enum class PartKind { control, propeller, wheel };
    struct PartSelection
    {
        PartKind kind;
        std::size_t index;
        bool operator==(const PartSelection&) const = default;
    };
    struct RotationTarget
    {
        PartSelection part;
        glm::vec3 pivot;
        glm::quat rotation;
    };
    struct RotationDrag
    {
        RotationTarget target;
        int axis;
        glm::vec2 pointer;
        glm::vec2 tangent;
        float pixelsPerRadian;
        std::optional<glm::vec3> startRadial;
        float rawAngle = 0;
        float angle = 0;
    };
    struct RotationGizmo
    {
        static constexpr std::size_t segments = 64;
        glm::vec2 center;
        std::array<std::array<glm::vec2, segments + 1>, 3> rings;
    };
    // A module waiting to be placed under the cursor, with its mirrored twin.
    struct Placement
    {
        ModuleMount module;
        std::optional<ModuleMount> mirror;
        bool blocked = false;
        bool replaces = false; // Clears structure voxels in its box.
    };
    struct Selection
    {
        glm::ivec3 low, high;
    };

    template <class Visit>
    static void forBox(glm::ivec3 low, glm::ivec3 high, Visit&& visit)
    {
        for (int z = low.z; z <= high.z; ++z)
            for (int y = low.y; y <= high.y; ++y)
                for (int x = low.x; x <= high.x; ++x) visit(glm::ivec3{x, y, z});
    }

    void initializeViewport();
    Button& addButton(Bounds bounds, std::string label, std::function<void()> action);
    void buildToolBar(float& y);

    // Layout and input.
    Layout layout(glm::vec2 windowSize) const;
    void buildButtons(const Layout& placement);
    void buildStructurePanel(float y);
    void buildPartsPanel(float y);
    void buildControlsPanel(float y);
    void buildLoadoutPanel(float y);
    void buildInspector(const Layout& placement);
    void buildViewBar(const Layout& placement);
    void buildEngineChooser(const Layout& placement);
    void setMode(Mode mode);
    void selectTool(Tool tool);
    void handleKeys(const Input& input, bool shift, bool control);
    void updateCamera();
    void frameCamera(float azimuth, float elevation);
    std::optional<Hover> pick(glm::vec2 windowSize, glm::vec2 cursor) const;
    std::optional<glm::ivec3> planeCell(glm::vec2 windowSize, glm::vec2 cursor, const Stroke& stroke) const;
    glm::vec3 rayEnd(glm::vec2 windowSize, glm::vec2 cursor) const;
    std::optional<VoxelHit> traceVoxels(glm::vec3 start, glm::vec3 end) const;
    bool hidden(glm::ivec3 cell) const;

    // Rotation gizmos for propellers, wheels and control surfaces.
    std::optional<RotationTarget> rotationTarget() const;
    glm::quat previewRotation(PartSelection part, glm::quat rotation) const;
    std::optional<RotationGizmo> rotationGizmo(const Layout& placement) const;
    std::optional<RotationDrag> pickRotationHandle(const Layout& placement) const;
    std::optional<glm::vec3> ringRadial(const RotationTarget& target, int axis, glm::vec2 pointer, glm::vec2 size) const;
    void selectPart(glm::vec2 windowSize, glm::vec2 cursor);
    void updateRotation(bool released, bool cancel, bool snap);
    std::array<glm::vec2, 3> viewAxisTips(const Layout& placement) const;
    bool snapViewAxis(const Layout& placement);
    void drawGizmos(UiCanvas& canvas, const Layout& placement) const;

    // Editing. Each user action is one undo step.
    void beginEdit();
    void edited();
    void undo();
    void redo();
    void replaceDesign(AircraftBlueprint design, std::string message);
    void startDesign(std::optional<std::uint8_t> engine);
    void changeLoadout(const AircraftLoadout& loadout);
    void clearSelection();
    std::vector<glm::ivec3> stamp(glm::ivec3 center) const;
    bool place(glm::ivec3 cell, std::uint8_t group);
    bool erase(glm::ivec3 cell);
    bool paint(glm::ivec3 cell, bool block);
    bool placeStamp(glm::ivec3 cell, std::uint8_t group);
    bool eraseStamp(glm::ivec3 cell);
    bool paintStamp(glm::ivec3 cell, bool block);
    bool assign(glm::ivec3 cell, std::uint8_t group);
    std::optional<glm::ivec3> mirrored(glm::ivec3 cell) const;
    std::uint8_t mirrorGroup(std::uint8_t group, bool create);
    void applyBox(glm::ivec3 first, glm::ivec3 last, bool remove);
    std::vector<glm::ivec3> lineCells(glm::ivec3 first, glm::ivec3 last) const;
    void applyLine(glm::ivec3 first, glm::ivec3 last, bool remove);
    void floodFill(glm::ivec3 seed, bool block);
    void moveSelection(glm::ivec3 step, bool copy);
    void selectionAction(const char* name, const std::function<bool(glm::ivec3, std::uint8_t, std::uint8_t)>& apply);
    void hollowSelection();
    void flipSelection();
    std::optional<Placement> modulePlacement(const Hover& hover, bool embed) const;
    bool placeModule(const Placement& placement);
    void pickUpModule(std::size_t index);
    void cancelMove();
    void turnModule(std::size_t index);
    void useTool(const Hover& hover, bool left, bool right, bool shift);
    void addControl(bool pair);
    void deleteSelection();

    // Drawing.
    void rebuildMeshes();
    void refreshReport() const;
    void drawOverlay(UiCanvas& canvas, const RenderView& view, const Layout& placement) const;
    void drawData(UiCanvas& canvas, glm::vec2 at, float width, float bottom) const;
    void drawButton(UiCanvas& canvas, const Button& button) const;
    const Mesh& wheelMesh(float strut) const;

    PerspectiveCamera& camera_;
    std::shared_ptr<AircraftBlueprint> blueprint_;
    AircraftLoadoutCapacity loadoutCapacity_;
    std::vector<AircraftBlueprint::Snapshot> undo_;
    std::vector<AircraftBlueprint::Snapshot> redo_;
    std::optional<AircraftBlueprint::Snapshot> pending_;
    std::optional<AircraftBlueprint::Snapshot> moveOrigin_; // Design before a module was picked up.
    bool movingSolidEngine_ = false;
    mutable std::unique_ptr<AircraftStructure> structure_;
    mutable std::unique_ptr<AircraftReport> report_;
    mutable bool reportDirty_ = true;
    float sinceEdit_ = 0;

    std::vector<std::shared_ptr<const Mesh>> partMeshes_;
    std::vector<VoxelGrid> partGrids_; // As shown: the section cut removes cells.
    std::shared_ptr<const Mesh> platformGrid_;
    std::shared_ptr<const Mesh> markerMesh_;
    std::array<std::array<std::shared_ptr<const Mesh>, 3>, moduleModels.size()> modulePreviews_;
    std::shared_ptr<const Mesh> propellerMesh_;
    std::shared_ptr<const Mesh> pylonMesh_;
    std::array<std::shared_ptr<const Mesh>, static_cast<std::size_t>(BombType::count)> bombMeshes_;
    mutable std::map<int, std::shared_ptr<const Mesh>> wheelMeshes_;
    std::shared_ptr<Material> material_;
    std::shared_ptr<Material> fixedMaterial_;
    std::shared_ptr<Material> addMaterial_;
    std::shared_ptr<Material> eraseMaterial_;
    std::shared_ptr<Material> replaceMaterial_;
    std::vector<std::shared_ptr<Material>> groupMaterials_;
    bool meshesDirty_ = true;

    std::vector<Button> buttons_;
    std::vector<Label> labels_;
    std::vector<std::pair<glm::vec2, glm::vec4>> marks_; // Small color tags beside list rows.
    std::size_t modalStart_ = 0; // First button of the engine chooser while it is open.
    float dataTop_ = 0;
    Layout placement_{};
    glm::vec2 pointer_{-1};
    std::optional<Hover> hover_;
    std::vector<std::pair<glm::ivec3, std::uint8_t>> preview_;
    bool previewErase_ = false;
    std::optional<Placement> placement3d_;
    std::optional<Stroke> stroke_;
    std::optional<glm::ivec3> boxStart_;
    bool boxErase_ = false;
    std::optional<glm::ivec3> lineStart_;
    bool lineErase_ = false;
    std::optional<glm::ivec3> selectStart_;
    std::optional<Selection> selection_;
    std::optional<glm::vec3> hingeStart_;
    std::optional<RotationDrag> rotationDrag_;

    glm::vec3 focus_{0, 0, -0.3f};
    float azimuth_;
    float elevation_;
    float distance_;
    bool orbiting_ = false;

    Mode mode_ = Mode::structure;
    Tool tool_ = Tool::place;
    workshop::View view_ = workshop::View::paint;
    BlockType block_ = BlockType::frame;
    std::uint8_t color_ = 1;
    int brushRadius_ = 0;
    bool sphereBrush_ = false;
    std::uint8_t moduleModel_ = 0;
    std::uint8_t moduleOrientation_ = 0;
    std::optional<int> cutAxis_;
    int cutLayer_ = 0;
    bool mirror_ = true;
    bool overlay_ = true;
    bool testing_ = false;
    float testTime_ = 0;
    float previewAlpha_ = 4.0f;
    std::optional<std::size_t> selectedControl_;
    std::optional<std::size_t> selectedModule_;
    std::optional<std::size_t> selectedPropeller_;
    std::optional<std::size_t> selectedWheel_;
    bool renaming_ = false;
    bool renameRecorded_ = false;
    bool confirmNew_ = false;
    bool choosingEngine_ = false;
    bool requestedFlight_ = false;
    std::string message_;
};
