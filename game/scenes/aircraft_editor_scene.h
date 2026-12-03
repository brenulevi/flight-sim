#pragma once

#include <array>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "flight/aircraft_analysis.h"
#include "flight/aircraft_blueprint.h"
#include "scene/scene.h"

class AircraftStructure;
class Material;
class Mesh;
class UiCanvas;

// The aircraft workshop. Players build voxel by voxel with typed blocks, mark control
// groups and assign them to pitch, roll and yaw, mount engines, wheels and the seat, and
// read the mass, balance, lift and control figures the analysis derives from the design.
class AircraftEditorScene final : public Scene
{
public:
    enum class Tool { place, erase, paint, box, assign, hinge, seat, engine, wheel, rotate };
    enum class Panel { data, controls, mounts, loadout };
    enum class View { paint, blocks, groups };

    explicit AircraftEditorScene(std::shared_ptr<AircraftBlueprint> blueprint);
    ~AircraftEditorScene() override;
    void update(const SceneUpdate& frame) override;
    std::string status() const override { return "MineFlight | Aircraft Workshop"; }

    Tool tool() const { return tool_; }
    Panel panel() const { return panel_; }
    const AircraftReport& report() const;
    std::optional<std::size_t> selectedControl() const { return selectedControl_; }
    std::size_t undoDepth() const { return undo_.size(); }
    const std::string& message() const { return message_; }

private:
    struct Bounds
    {
        glm::vec2 position{0}, size{0};
        bool contains(glm::vec2 point) const;
    };
    enum class Icon { none, place, erase, paint, box, assign, hinge, seat, engine, wheel, rotate, mirror, view, overlay, test };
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
    enum class PartKind { control, engine, wheel };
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

    Layout layout(glm::vec2 windowSize) const;
    void buildButtons(const Layout& placement);
    void selectTool(Tool tool);
    void updateCamera();
    void frameCamera(float azimuth, float elevation);
    std::optional<Hover> pick(glm::vec2 windowSize, glm::vec2 cursor) const;
    std::optional<glm::ivec3> planeCell(glm::vec2 windowSize, glm::vec2 cursor, const Stroke& stroke) const;
    glm::vec3 rayEnd(glm::vec2 windowSize, glm::vec2 cursor) const;
    std::optional<VoxelHit> traceVoxels(glm::vec3 start, glm::vec3 end) const;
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
    void edited(bool layoutChanged = false);
    void undo();
    void redo();
    void replaceDesign(AircraftBlueprint design, std::string message);
    void changeLoadout(const AircraftLoadout& loadout);
    bool place(glm::ivec3 cell, std::uint8_t group);
    bool erase(glm::ivec3 cell);
    bool paint(glm::ivec3 cell, bool block);
    bool assign(glm::ivec3 cell, std::uint8_t group);
    std::optional<glm::ivec3> mirrored(glm::ivec3 cell) const;
    std::uint8_t mirrorGroup(std::uint8_t group, bool create);
    void applyBox(glm::ivec3 first, glm::ivec3 last, bool remove);
    void useTool(const Hover& hover, bool left, bool right, bool shift);
    void addControl(bool pair);
    void deleteSelection();

    void rebuildMeshes();
    void refreshReport() const;
    void submitWorkshop(RenderQueue& queue) const;
    void draw(UiCanvas& canvas, const RenderView& view) const;
    void drawOverlay(UiCanvas& canvas, const RenderView& view, const Layout& placement) const;
    void drawPanel(UiCanvas& canvas, const Layout& placement) const;
    void drawButton(UiCanvas& canvas, const Button& button) const;
    const Mesh& wheelMesh(float strut) const;

    std::shared_ptr<AircraftBlueprint> blueprint_;
    AircraftLoadoutCapacity loadoutCapacity_;
    std::vector<AircraftBlueprint::Snapshot> undo_;
    std::vector<AircraftBlueprint::Snapshot> redo_;
    std::optional<AircraftBlueprint::Snapshot> pending_;
    mutable std::unique_ptr<AircraftStructure> structure_;
    mutable std::unique_ptr<AircraftReport> report_;
    mutable bool reportDirty_ = true;
    float sinceEdit_ = 0;

    std::vector<std::shared_ptr<const Mesh>> partMeshes_;
    std::vector<VoxelGrid> partGrids_;
    std::shared_ptr<const Mesh> platformGrid_;
    std::shared_ptr<const Mesh> markerMesh_;
    std::array<std::shared_ptr<const Mesh>, 2> engineMeshes_;
    mutable std::map<int, std::shared_ptr<const Mesh>> wheelMeshes_;
    std::shared_ptr<Material> material_;
    std::shared_ptr<Material> fixedMaterial_;
    std::shared_ptr<Material> addMaterial_;
    std::shared_ptr<Material> eraseMaterial_;
    std::vector<std::shared_ptr<Material>> groupMaterials_;
    bool meshesDirty_ = true;

    std::vector<Button> buttons_;
    Layout placement_{};
    glm::vec2 pointer_{-1};
    std::optional<Hover> hover_;
    std::vector<std::pair<glm::ivec3, std::uint8_t>> preview_;
    bool previewErase_ = false;
    std::optional<Stroke> stroke_;
    std::optional<glm::ivec3> boxStart_;
    bool boxErase_ = false;
    std::optional<glm::vec3> hingeStart_;
    std::optional<RotationDrag> rotationDrag_;

    glm::vec3 focus_{0, 0, -0.3f};
    float azimuth_;
    float elevation_;
    float distance_;
    bool orbiting_ = false;

    Tool tool_ = Tool::place;
    Panel panel_ = Panel::data;
    View view_ = View::paint;
    BlockType block_ = BlockType::frame;
    std::uint8_t color_ = 1;
    EngineKind engineKind_ = EngineKind::propeller;
    bool mirror_ = true;
    bool overlay_ = true;
    bool testing_ = false;
    float testTime_ = 0;
    float previewAlpha_ = 4.0f;
    std::optional<std::size_t> selectedControl_;
    std::optional<std::size_t> selectedEngine_;
    std::optional<std::size_t> selectedWheel_;
    bool renaming_ = false;
    bool renameRecorded_ = false;
    bool confirmNew_ = false;
    bool requestedFlight_ = false;
    std::string message_;
};
