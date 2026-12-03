#include "aircraft_editor_scene.h"

#include "editor/aircraft_editor_style.h"
#include "editor/aircraft_workshop.h"
#include "scene/scene_manager.h"
#include "scene_ids.h"

AircraftEditorScene::AircraftEditorScene(std::shared_ptr<AircraftBlueprint> blueprint)
    : Scene(glm::radians(45.0f), 0.03f, 120.0f),
      workshop_(std::make_unique<AircraftWorkshop>(std::move(blueprint), camera()))
{
    environment_.sky.color = glm::vec3(workshop::backdrop);
    environment_.ambientLight = glm::vec3{0.59f, 0.64f, 0.68f};
    const auto lamp = entities_.create();
    entities_.emplace<Transform>(lamp, Transform{{0, 0, 0},
        glm::quatLookAtRH(glm::normalize(glm::vec3{-0.7f, -1.0f, 0.5f}), {0, 1, 0})});
    entities_.emplace<DirectionalLightComponent>(lamp, glm::vec3{0.40f, 0.40f, 0.36f}, 9.0f);

    addRenderSource([this](RenderQueue& queue) { workshop_->submitWorkshop(queue); });
    addUiLayer([this](UiCanvas& canvas, const RenderView& view) { workshop_->draw(canvas, view); });
}

AircraftEditorScene::~AircraftEditorScene() = default;

void AircraftEditorScene::update(const SceneUpdate& frame)
{
    switch (workshop_->update(frame.input, {frame.inputWidth, frame.inputHeight}, frame.deltaSeconds))
    {
    case AircraftWorkshop::Action::none: break;
    case AircraftWorkshop::Action::returnToFlight: frame.scenes.requestScene(flightSceneId); break;
    case AircraftWorkshop::Action::testFlight: frame.scenes.requestScene(aircraftTestFlightSceneId); break;
    }
}

AircraftEditorScene::Mode AircraftEditorScene::mode() const { return workshop_->mode(); }
AircraftEditorScene::Tool AircraftEditorScene::tool() const { return workshop_->tool(); }
const AircraftReport& AircraftEditorScene::report() const { return workshop_->report(); }
std::optional<std::size_t> AircraftEditorScene::selectedControl() const { return workshop_->selectedControl(); }
std::optional<std::size_t> AircraftEditorScene::selectedModule() const { return workshop_->selectedModule(); }
std::optional<std::size_t> AircraftEditorScene::selectedPropeller() const { return workshop_->selectedPropeller(); }
std::size_t AircraftEditorScene::undoDepth() const { return workshop_->undoDepth(); }
const std::string& AircraftEditorScene::message() const { return workshop_->message(); }
bool AircraftEditorScene::choosingEngine() const { return workshop_->choosingEngine(); }

std::optional<glm::vec2> AircraftEditorScene::buttonCenter(std::string_view label, std::size_t nth) const
{
    return workshop_->buttonCenter(label, nth);
}
