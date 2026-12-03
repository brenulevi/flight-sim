#pragma once

#include <deque>

#include "scene/scene.h"
#include "flight_pause_menu.h"
#include "net/flight_session.h"
#include "flight/flight_world.h"
#include "flight/flight_audio.h"
#include "flight/flight_camera.h"
#include "flight/flight_controls.h"
#include "flight/flight_force_overlay.h"
#include "flight/flight_hud.h"
#include "flight/flight_target_hud.h"
#include "flight/flight_weapon_hud.h"

class FlightScene final : public Scene
{
public:
    explicit FlightScene(WorldMode mode = WorldMode::offline, std::string_view address = {},
                         std::uint16_t port = flightDefaultPort, bool runwayStart = false,
                         const AircraftBlueprint* blueprint = nullptr);
    void onEnter() override;
    void onExit() noexcept override;
    void update(const SceneUpdate& frame) override;
    std::string status() const override;
    bool capturesCursor() const override { return !pauseMenu_.open(); }

private:
    void updateSun();
    void updatePilotControls(const SceneUpdate& frame);
    void addFeedEvent(FlightFeedEvent event);
    void buildFeed(UiCanvas& canvas, const RenderView& view) const;
    void buildConnectionStatus(UiCanvas& canvas, const RenderView& view) const;

    struct FeedLine
    {
        std::string text;
        glm::vec3 color;
        float remaining;
    };

    FlightWorld world_;
    std::deque<FeedLine> feed_;
    std::optional<FlightAudio> audio_;
    std::optional<FlightHost> host_;
    std::optional<FlightClient> client_;
    FlightCamera camera_;
    FlightControls controls_;
    FlightHud hud_;
    FlightTargeting targeting_;
    FlightTargetHud targetHud_;
    FlightWeaponHud weaponHud_;
    std::optional<BombImpact> bombAim_;
    FlightForceOverlay forceOverlay_;
    FlightPauseMenu pauseMenu_;
    entt::entity sun_ = entt::null;
    float disconnectedSeconds_ = 0.0f;
    bool showWireframe_ = false;
    bool showForces_ = false;
};
