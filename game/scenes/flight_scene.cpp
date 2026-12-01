#include "flight_scene.h"

#include "platform/input.h"
#include "scene_ids.h"
#include "scene/scene_manager.h"

FlightScene::FlightScene()
    : Scene(glm::radians(64.0f), 1.0f, TerrainStreamer::viewDistance * 2.0f),
      world_(entities_), camera_(world_.terrain(), Scene::camera())
{
    world_.spawnAiAircraft();
    environment_.ambientLight = glm::vec3{0.48f};
    environment_.sky.color = {0.62f, 0.76f, 0.87f};
    const float fogEnd = TerrainStreamer::viewDistance;
    environment_.fog = {true, environment_.sky.color, fogEnd * 0.55f, fogEnd};
    sun_ = entities_.create();
    entities_.emplace<Transform>(sun_, Transform{glm::vec3{0},
        glm::quatLookAtRH(glm::normalize(glm::vec3{0.72f, -0.55f, 0.42f}), glm::vec3{0, 1, 0})});
    entities_.emplace<DirectionalLightComponent>(sun_, glm::vec3{0.52f}, 480.0f,
        DirectionalShadowSettings{2048, 850.0f, 64.0f, 1.5f, 2.0f});
    world_.dropCube(camera_.freePosition(), camera_.forward());
    camera_.resetChase(world_.aircraft().state().aim);
    camera_.updateChase(world_.aircraft().transform(), world_.aircraft().state(), world_.crashPoint(), 0);
    updateSun();
    addRenderSource([this](RenderQueue& queue) { world_.submitTerrain(queue, showWireframe_); });
    addUiLayer([this](UiCanvas& canvas, const RenderView& view) {
        if (!camera_.flying()) return;
        const auto& aircraft = world_.aircraft();
        const auto& pose = aircraft.transform();
        hud_.build(canvas, view.viewProjection(), view.width, view.height, aircraft.state(), pose.rotation,
                   pose.position.y - world_.terrain().heightAt(pose.position.x, pose.position.z),
                   targeting_.target() != entt::null);
    });
    addUiLayer([this](UiCanvas& canvas, const RenderView& view) {
        const auto observer = world_.aircraft().entity();
        targetHud_.build(canvas, view, entities_, observer, targeting_.info(entities_, observer, world_.physics(), world_.terrain()));
    });
}

void FlightScene::updateSun()
{
    const auto& eye = camera_.camera().position();
    entities_.get<Transform>(sun_).position = {eye.x, world_.terrain().heightAt(eye.x, eye.z) + 100.0f, eye.z};
}

void FlightScene::update(const SceneUpdate& frame)
{
    const auto& input = frame.input;
    if (input.key(GLFW_KEY_F2).pressed)
    {
        frame.scenes.requestScene(sandboxSceneId);
        return;
    }
    if (input.key(GLFW_KEY_F3).pressed) showWireframe_ = !showWireframe_;
    auto& aircraft = world_.aircraft();
    if (input.key(GLFW_KEY_V).pressed) camera_.cycleZoom();
    if (input.key(GLFW_KEY_F4).pressed) camera_.toggle(aircraft.state(), aircraft.transform());
    camera_.setAimZoom(frame.cursorCaptured && input.key(GLFW_KEY_Z).down);
    const glm::vec2 mouse = frame.cursorCaptured ? glm::vec2(input.cursorDelta()) : glm::vec2{0};
    if (camera_.flying())
    {
        if (input.key(GLFW_KEY_R).pressed)
        {
            aircraft.reset();
            targeting_.clear();
            camera_.resetChase(aircraft.state().aim);
            camera_.updateChase(aircraft.transform(), aircraft.state(), world_.crashPoint(), 0);
        }
        camera_.updateLookAround(frame.cursorCaptured && input.key(GLFW_KEY_C).down && !aircraft.state().crashed,
                                  frame.deltaSeconds, mouse);
        controls_.update(aircraft.state(), aircraft.transform().rotation, camera_.steeringCamera(), input, frame.deltaSeconds, mouse,
                         frame.inputWidth, frame.inputHeight);
    }
    else
    {
        camera_.updateFree(input, frame.deltaSeconds, mouse);
        if (input.key(GLFW_KEY_R).pressed) world_.dropCube(camera_.freePosition(), camera_.forward());
    }
    world_.update(frame.deltaSeconds);
    if (camera_.flying()) camera_.updateChase(aircraft.transform(), aircraft.state(), world_.crashPoint(), frame.deltaSeconds);
    targeting_.update(entities_, aircraft.entity(), camera_.camera().position(), world_.terrain());
    if (frame.cursorCaptured && frame.inputWidth > 0 && frame.inputHeight > 0 &&
        input.mouseButton(GLFW_MOUSE_BUTTON_MIDDLE).pressed)
    {
        const auto aim = camera_.flying() ? aircraft.state().steeringDirection(aircraft.transform().rotation) : camera_.forward();
        const float aspect = frame.inputHeight > 0 ? static_cast<float>(frame.inputWidth) / frame.inputHeight : 1.0f;
        targeting_.designate(entities_, aircraft.entity(), camera_.camera().position(), aim,
                             camera_.camera().projection(aspect) * camera_.camera().view(),
                             {static_cast<float>(frame.inputWidth), static_cast<float>(frame.inputHeight)}, world_.terrain());
    }
    world_.streamTerrain(camera_.camera().position());
    updateSun();
}
