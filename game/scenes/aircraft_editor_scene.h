#pragma once

#include <memory>
#include <optional>

#include "flight/aircraft_blueprint.h"
#include "scene/scene.h"

class AircraftEditorScene final : public Scene
{
public:
    explicit AircraftEditorScene(std::shared_ptr<AircraftBlueprint> blueprint);
    ~AircraftEditorScene() override;
    void update(const SceneUpdate& frame) override;
    std::string status() const override { return "MineFlight | Aircraft Workshop"; }

private:
    enum class Tool { voxels, seat, engine, noseGear, leftGear, rightGear, hinge };

    struct Face
    {
        AircraftAttachment anchor;
        glm::vec3 normal;
    };

    void updateCamera();
    void rebuildPart(std::size_t part);
    void rebuildWheels();
    std::optional<Face> pickFace(glm::vec2 windowSize, glm::vec2 cursor) const;
    std::array<std::optional<AircraftAttachment>, 2> voxelTargets(const Face& face, bool erase) const;
    void assignModule(const Face& face);
    void submitWorkshop(RenderQueue& queue) const;
    void draw(UiCanvas& canvas, const RenderView& view) const;
    void drawPlan(UiCanvas& canvas, glm::vec2 offset) const;

    std::shared_ptr<AircraftBlueprint> blueprint_;
    std::array<std::shared_ptr<const Mesh>, AircraftLayout::partCount> partMeshes_;
    std::array<std::shared_ptr<const Mesh>, 3> wheelMeshes_;
    std::shared_ptr<const Mesh> platformGrid_;
    std::shared_ptr<const Mesh> previewMesh_;
    std::shared_ptr<Material> material_;
    std::shared_ptr<Material> fixedMaterial_;
    std::shared_ptr<Material> addMaterial_;
    std::shared_ptr<Material> eraseMaterial_;
    std::array<std::optional<AircraftAttachment>, 2> preview_;
    std::array<std::vector<glm::vec2>, AircraftLayout::partCount> planOutlines_;
    std::optional<Face> hovered_;
    std::optional<AircraftAttachment> hingeStart_;
    std::optional<std::size_t> activePart_;
    std::unique_ptr<class AircraftStructure> previewStructure_;
    glm::vec2 pointer_{-1.0f};
    glm::vec3 focus_{0.0f};
    float azimuth_;
    float elevation_;
    float distance_;
    float previewAngle_ = 0.0f;
    int minLayer_ = 0;
    int maxLayer_ = 0;
    int layer_ = -2;
    std::uint8_t materialIndex_ = 1;
    Tool tool_ = Tool::voxels;
    bool showPlan_ = false;
    bool orbiting_ = false;
    bool erasing_ = false;
    bool mirror_ = false;
    std::string message_;

};
