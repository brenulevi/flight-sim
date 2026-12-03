#include "flight_scene.h"

#include <algorithm>
#include "platform/input.h"
#include "scene_ids.h"
#include "scene/scene_manager.h"
#include "ui/ui_canvas.h"
#include "terrain/airfield.h"

FlightScene::FlightScene(WorldMode mode, std::string_view address, std::uint16_t port, bool runwayStart,
                         const AircraftBlueprint* blueprint)
    : Scene(glm::radians(64.0f), 1.0f, TerrainStreamer::viewDistance * 2.0f),
      world_(entities_, mode, runwayStart, blueprint), camera_(world_.terrain(), Scene::camera())
{
    if (mode == WorldMode::offline) world_.spawnAiAircraft();
    const auto feed = [this](FlightFeedEvent event) { addFeedEvent(event); };
    if (mode == WorldMode::host) host_.emplace(world_, port, true, feed);
    if (mode == WorldMode::client) client_.emplace(world_, address, port, feed);
    environment_.ambientLight = glm::vec3{0.48f};
    environment_.sky.color = {0.71f, 0.82f, 0.89f};
    environment_.sky.gradient.emplace();
    const float fogEnd = TerrainStreamer::viewDistance;
    environment_.fog = {true, environment_.sky.color, fogEnd * 0.55f, fogEnd,
                        HeightFogSettings{.baseHeight = Airfield::elevation, .scaleHeight = 260.0f, .density = 0.00034f}};
    sun_ = entities_.create();
    entities_.emplace<Transform>(sun_, Transform{glm::vec3{0},
        glm::quatLookAtRH(glm::normalize(glm::vec3{0.72f, -0.55f, 0.42f}), glm::vec3{0, 1, 0})});
    entities_.emplace<DirectionalLightComponent>(sun_, glm::vec3{0.52f}, 480.0f,
        DirectionalShadowSettings{2048, 850.0f, 64.0f, 1.5f, 2.0f});
    world_.dropCube(camera_.freePosition(), camera_.forward());
    camera_.resetChase(world_.aircraft().state().aim);
    camera_.updateChase(world_.aircraft().transform(), world_.aircraft().state(), world_.aircraft().transform().position, 0);
    updateSun();
    addRenderSource([this](RenderQueue& queue) {
        world_.submitTerrain(queue, showWireframe_);
        world_.submitOrdnance(queue);
    });
    addUiLayer([this](UiCanvas& canvas, const RenderView& view) {
        if (!camera_.flying() || (client_ && !client_->connected())) return;
        const auto& aircraft = world_.aircraft();
        const auto& pose = aircraft.transform();
        hud_.build(canvas, view.viewProjection(), view.width, view.height, aircraft.state(), pose.rotation,
                   pose.position.y - world_.terrain().heightAt(pose.position.x, pose.position.z),
                   targeting_.target() != entt::null, world_.weapons().reloadProgress(),
                   glm::vec2{Airfield::centerX - pose.position.x, (Airfield::northEnd + Airfield::southEnd) * 0.5f - pose.position.z});
    });
    addUiLayer([this](UiCanvas& canvas, const RenderView& view) {
        const auto& aircraft = world_.aircraft();
        if (!camera_.flying() || aircraft.state().crashed || (client_ && !client_->connected())) return;
        std::optional<BodyState> target;
        if (targeting_.target()!=entt::null) target=world_.bodyState(targeting_.target());
        weaponHud_.build(canvas,view,world_.weapons(),world_.bodyState(aircraft),world_.terrain(),target);
        weaponHud_.buildBombs(canvas, view, world_, bombAim_ ? &*bombAim_ : nullptr);
    });
    addUiLayer([this](UiCanvas& canvas, const RenderView& view) {
        if (client_ && !client_->connected()) return;
        const auto observer = world_.aircraft().entity();
        targetHud_.build(canvas, view, entities_, observer, targeting_.info(entities_, observer, world_.physics(), world_.terrain()));
    });
    addUiLayer([this](UiCanvas& canvas, const RenderView& view) {
        if (!showForces_ || (client_ && !client_->connected())) return;
        const auto& aircraft = world_.aircraft();
        forceOverlay_.build(canvas, view, world_.bodyState(aircraft), aircraft.state(), world_.terrain());
    });
    if (client_)
        addUiLayer([this](UiCanvas& canvas, const RenderView& view) { buildConnectionStatus(canvas, view); });
    addUiLayer([this](UiCanvas& canvas, const RenderView& view) {
        pauseMenu_.draw(canvas, view, host_.has_value() || client_.has_value(), host_.has_value());
    });
    addUiLayer([this](UiCanvas& canvas, const RenderView& view) { buildFeed(canvas, view); });
}

void FlightScene::addFeedEvent(FlightFeedEvent event)
{
    constexpr float lifetime = 6.0f;
    const auto pilot = event.local ? std::string{"YOU"} : "PILOT " + std::to_string(event.pilot);
    switch (event.kind)
    {
    case FlightFeedKind::connected:
        feed_.push_front({pilot + " CONNECTED", {0.60f, 1.0f, 0.71f}, lifetime});
        break;
    case FlightFeedKind::disconnected:
        feed_.push_front({pilot + " DISCONNECTED", {0.82f, 0.89f, 0.96f}, lifetime});
        break;
    case FlightFeedKind::destroyed:
        feed_.push_front({event.local ? "YOUR AIRCRAFT WAS DESTROYED" : pilot + " WAS DESTROYED",
                          {1.0f, 0.55f, 0.49f}, lifetime});
        break;
    }
    constexpr std::size_t maxLines = 5;
    if (feed_.size() > maxLines) feed_.pop_back();
}

void FlightScene::buildFeed(UiCanvas& canvas, const RenderView& view) const
{
    if (feed_.empty() || view.width <= 0 || view.height <= 0) return;
    const float scale = std::min({view.width / 520.0f, view.height / 600.0f, 1.75f});
    const glm::vec2 size{view.width / scale, view.height / scale};
    canvas.setSize(size);
    constexpr float textScale = 1.25f;
    float y = 18.0f;
    for (const auto& line : feed_)
    {
        const float opacity = std::min(1.0f, line.remaining);
        const float width = canvas.measureText(line.text, textScale).x + 20.0f;
        const glm::vec2 point{size.x - width - 18.0f, y};
        canvas.rectangle(point, {width, 23.0f}, {0.026f, 0.036f, 0.05f, 0.76f * opacity});
        canvas.rectangle(point + glm::vec2{width - 2.0f, 0}, {2.0f, 23.0f}, {line.color, opacity});
        canvas.text(point + glm::vec2{9.0f, 7.0f}, line.text, textScale, {line.color, opacity});
        y += 27.0f;
    }
}

void FlightScene::onEnter()
{
    audio_.emplace();
    if (audio_->available())
    {
        world_.setSoundSink([this](const WorldSoundEvent& event) { audio_->enqueue(event); });
    }
}

void FlightScene::buildConnectionStatus(UiCanvas& canvas, const RenderView& view) const
{
    if (client_->connected() || pauseMenu_.open()) return;
    const float scale = std::min(view.width / 560.0f, view.height / 400.0f);
    const glm::vec2 size{view.width / scale, view.height / scale};
    canvas.setSize(size);
    const auto position = size * 0.5f - glm::vec2{224, 48};
    const glm::vec4 accent{0.40f, 0.91f, 0.81f, 1.0f};
    canvas.rectangle(position, {448, 96}, {0.035f, 0.065f, 0.09f, 0.94f});
    canvas.rectangle(position, {448, 2}, accent);
    canvas.text(position + glm::vec2{16, 16}, client_->status(), 1.55f, accent);
    if (disconnectedSeconds_ >= 10.0f)
        canvas.text(position + glm::vec2{16, 42}, "No reply yet. Still trying.", 1.4f, {1.0f, 0.76f, 0.52f, 1.0f});
    canvas.text(position + glm::vec2{16, 68}, "Esc for the pause menu", 1.4f, {0.9f, 0.96f, 0.98f, 1.0f});
}

void FlightScene::onExit() noexcept
{
    world_.setSoundSink({});
    audio_.reset();
}

std::string FlightScene::status() const
{
    if (host_) return "MineFlight | " + host_->status();
    if (client_) return "MineFlight | " + client_->status();
    return {};
}

void FlightScene::updateSun()
{
    const auto& eye = camera_.camera().position();
    entities_.get<Transform>(sun_).position = {eye.x, world_.terrain().heightAt(eye.x, eye.z) + 100.0f, eye.z};
}

void FlightScene::update(const SceneUpdate& frame)
{
    const auto& input = frame.input;
    const bool wasPaused = pauseMenu_.open();
    const auto pauseAction = pauseMenu_.update(frame);
    if (input.key(GLFW_KEY_F1).pressed || pauseAction == FlightPauseMenu::Action::disconnect)
    {
        frame.scenes.requestScene(mainMenuSceneId);
        return;
    }
    const bool paused = pauseMenu_.open();
    const bool controlsEnabled = !paused && !wasPaused;
    if (controlsEnabled && !host_ && !client_ && input.key(GLFW_KEY_F6).pressed)
    {
        frame.scenes.requestScene(aircraftEditorSceneId);
        return;
    }
    if (controlsEnabled && input.key(GLFW_KEY_F2).pressed)
    {
        frame.scenes.requestScene(sandboxSceneId);
        return;
    }
    if (paused && !host_ && !client_)
    {
        if (!wasPaused && audio_) audio_->update(world_, entities_, camera_.camera(), 0, camera_.flying(), false);
        return;
    }
    for (auto& line : feed_) line.remaining -= frame.deltaSeconds;
    while (!feed_.empty() && feed_.back().remaining <= 0) feed_.pop_back();
    if (controlsEnabled && input.key(GLFW_KEY_F3).pressed) showWireframe_ = !showWireframe_;
    if (controlsEnabled && input.key(GLFW_KEY_F5).pressed) showForces_ = !showForces_;
    auto& aircraft = world_.aircraft();
    if (host_) host_->receive();
    if (client_)
    {
        world_.update(frame.deltaSeconds);
        if (client_->receive(frame.deltaSeconds))
        {
            targeting_.clear();
            camera_.resetChase(aircraft.state().aim);
            if (camera_.flying())
                camera_.updateChase(aircraft.transform(), aircraft.state(), aircraft.transform().position, 0);
        }
        if (!client_->connected())
        {
            disconnectedSeconds_ += frame.deltaSeconds;
            client_->sendControls(frame.deltaSeconds);
            if (audio_) audio_->update(world_, entities_, camera_.camera(), frame.deltaSeconds, camera_.flying(), false);
            world_.streamTerrain(camera_.camera().position());
            updateSun();
            return;
        }
        disconnectedSeconds_ = 0.0f;
    }
    if (controlsEnabled) updatePilotControls(frame);
    else
    {
        FlightControls::release(aircraft.state(), aircraft.transform().rotation);
        camera_.setAimZoom(false);
        camera_.updateLookAround(false, frame.deltaSeconds, {});
    }
    const bool trigger = controlsEnabled && camera_.flying() && frame.cursorCaptured &&
                         input.mouseButton(GLFW_MOUSE_BUTTON_LEFT).down;
    if (client_)
    {
        client_->setTrigger(trigger);
        client_->sendControls(frame.deltaSeconds);
    }
    else
    {
        world_.weapons().setTrigger(trigger);
        const bool wasCrashed = aircraft.state().crashed;
        world_.update(frame.deltaSeconds);
        if (host_) host_->broadcast(frame.deltaSeconds);
        else if (!wasCrashed && aircraft.state().crashed) addFeedEvent({FlightFeedKind::destroyed, 0, true});
    }
    if (camera_.flying()) camera_.updateChase(aircraft.transform(), aircraft.state(),
        client_ ? aircraft.transform().position : world_.crashPoint(), frame.deltaSeconds);
    targeting_.update(entities_, aircraft.entity(), camera_.camera().position(), world_.terrain());
    if (controlsEnabled && frame.cursorCaptured && frame.inputWidth > 0 && frame.inputHeight > 0 &&
        input.mouseButton(GLFW_MOUSE_BUTTON_MIDDLE).pressed)
    {
        const auto aim = camera_.flying() ? aircraft.state().aim : camera_.forward();
        const float aspect = static_cast<float>(frame.inputWidth) / frame.inputHeight;
        targeting_.designate(entities_, aircraft.entity(), camera_.camera().position(), aim,
                             camera_.camera().projection(aspect) * camera_.camera().view(),
                             {static_cast<float>(frame.inputWidth), static_cast<float>(frame.inputHeight)}, world_.terrain());
    }
    if (audio_) audio_->update(world_, entities_, camera_.camera(), frame.deltaSeconds, camera_.flying(), true);
    world_.streamTerrain(camera_.camera().position());
    if (world_.hasPylons())
    {
        bombAim_ = camera_.flying() ? world_.predictBombImpact() : std::nullopt;
        world_.setGroundMarker(bombAim_ ? std::optional{bombAim_->point} : std::nullopt);
    }
    updateSun();
}

void FlightScene::updatePilotControls(const SceneUpdate& frame)
{
    const auto& input = frame.input;
    auto& aircraft = world_.aircraft();
    if (input.key(GLFW_KEY_V).pressed) camera_.cycleZoom();
    if (input.key(GLFW_KEY_F4).pressed) camera_.toggle(aircraft.state(), aircraft.transform());
    camera_.setAimZoom(frame.cursorCaptured && input.key(GLFW_KEY_Z).down);
    const glm::vec2 mouse = frame.cursorCaptured ? glm::vec2(input.cursorDelta()) : glm::vec2{0};
    if (input.key(GLFW_KEY_R).pressed)
    {
        if (aircraft.state().crashed)
        {
            if (client_) client_->requestReset();
            else
            {
                if (host_) host_->resetLocalPilot();
                else world_.resetAircraft();
                targeting_.clear();
                camera_.resetChase(aircraft.state().aim);
                if (camera_.flying())
                    camera_.updateChase(aircraft.transform(), aircraft.state(), world_.crashPoint(), 0);
            }
        }
        else if (client_) client_->requestReload();
        else world_.weapons().requestReload();
    }
    if (camera_.flying())
    {
        if (frame.cursorCaptured)
        {
            if (input.key(GLFW_KEY_G).pressed) world_.cycleBomb();
            if (input.key(GLFW_KEY_B).pressed) world_.releaseBomb();
        }
        camera_.updateLookAround(frame.cursorCaptured && input.key(GLFW_KEY_C).down && !aircraft.state().crashed,
                                  frame.deltaSeconds, mouse);
        controls_.update(aircraft.state(), aircraft.transform().rotation, camera_.steeringCamera(), input, frame.deltaSeconds, mouse,
                         frame.inputWidth, frame.inputHeight);
    }
    else
    {
        camera_.updateFree(input, frame.deltaSeconds, mouse);
    }
}
