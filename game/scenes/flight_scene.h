#pragma once

#include "scene/scene.h"
#include "net/flight_session.h"
#include "flight/flight_world.h"
#include "flight/flight_audio.h"
#include "flight/flight_camera.h"
#include "flight/flight_controls.h"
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
    bool capturesCursor() const override { return true; }

private:
    void updateSun();

    FlightWorld world_;
    std::optional<FlightAudio> audio_;
    std::optional<FlightHost> host_;
    std::optional<FlightClient> client_;
    FlightCamera camera_;
    FlightControls controls_;
    FlightHud hud_;
    FlightTargeting targeting_;
    FlightTargetHud targetHud_;
    FlightWeaponHud weaponHud_;
    entt::entity sun_ = entt::null;
    bool showWireframe_ = false;
};
