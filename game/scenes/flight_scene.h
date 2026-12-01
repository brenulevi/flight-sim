#pragma once

#include "scene/scene.h"
#include "flight/flight_world.h"
#include "flight/flight_camera.h"
#include "flight/flight_controls.h"
#include "flight/flight_hud.h"
#include "flight/flight_target_hud.h"

class FlightScene final : public Scene
{
public:
    FlightScene();
    void update(const SceneUpdate& frame) override;
    bool capturesCursor() const override { return true; }

private:
    void updateSun();

    FlightWorld world_;
    FlightCamera camera_;
    FlightControls controls_;
    FlightHud hud_;
    FlightTargeting targeting_;
    FlightTargetHud targetHud_;
    entt::entity sun_ = entt::null;
    bool showWireframe_ = false;
};
