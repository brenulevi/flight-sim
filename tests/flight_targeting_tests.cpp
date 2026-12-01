#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <stdexcept>

#include "flight/flight_model.h"
#include "flight/flight_target_hud.h"
#include "rendering/perspective_camera.h"
#include "terrain/terrain.h"
#include "ui/ui_canvas.h"

namespace
{
    void require(bool value, const char* message)
    {
        if (!value) throw std::runtime_error(message);
    }

    struct Fixture
    {
        entt::registry entities;
        PhysicsWorld physics{entities};
        Terrain terrain{42617u};
        PerspectiveCamera camera{glm::radians(64.0f), 1, 12000};
        FlightTargeting targeting;
        entt::entity own = aircraft({0, 1200, 0}, {0, 0, -80});

        Fixture() { camera.lookAt({0, 1200, 0}, {0, 1200, -1}); }
        entt::entity aircraft(glm::vec3 position, glm::vec3 velocity = {0, 0, -50})
        {
            const auto entity = entities.create();
            entities.emplace<Transform>(entity, Transform{position});
            entities.emplace<Aircraft>(entity);
            physics.attachBox(entity, {1, 1, 2}, Aircraft::mass);
            physics.setVelocity(entity, velocity, glm::vec3{0});
            return entity;
        }
        RenderView view(int width = 800, int height = 600) const
        {
            return {width,height,camera.projection(static_cast<float>(width)/height),camera.view(),camera.position()};
        }
        void click(glm::vec3 aim = {0, 0, -1}, int width = 800, int height = 600)
        {
            targeting.designate(entities, own, camera.position(), aim, view(width,height).viewProjection(),
                                 {static_cast<float>(width),static_cast<float>(height)}, terrain);
        }
        void move(entt::entity entity, glm::vec3 position)
        {
            physics.resetBody(entity, {position}, {0, 0, -50}, glm::vec3{0});
        }
        void update() { targeting.update(entities, own, camera.position(), terrain); }
    };

    void acquisitionAndTracking()
    {
        Fixture f;
        const auto near = f.aircraft({0,1200,-1000});
        f.aircraft({0,1200,-2000});
        f.aircraft({0,1200,100});
        f.click();
        require(f.targeting.target() == near, "Targeting did not choose the nearest aligned aircraft or excluded itself incorrectly");
        f.move(near, {1200,1200,1000});
        f.update();
        require(f.targeting.target() == near, "Lock was lost when the target left the camera view");
        f.move(near, {0,1200,-1000});
        f.click();
        require(f.targeting.target() == entt::null, "Clicking the same aircraft did not release it");
        f.click();
        f.click(glm::normalize(glm::vec3{0.5f,0,-1}));
        require(f.targeting.target() == entt::null, "Clicking empty space did not release the target");

        f.move(near, {250,1200,-1000});
        f.click(glm::normalize(glm::vec3{0.25f,0,-1}));
        require(f.targeting.target() == near, "Designation ignored an aim marker away from screen center");
        f.move(near, {0,1200,-1000});
        f.targeting.clear();
        f.click({0,0,-1}, 1600, 1200);
        require(f.targeting.target() == near, "Target acquisition changed with viewport resolution");
    }

    void invalidAndOccludedTargets()
    {
        Fixture f;
        const auto target = f.aircraft({0,1200,-1000});
        f.click();
        f.entities.get<Aircraft>(target).crashed = true;
        f.update();
        require(f.targeting.target() == entt::null, "A crashed target retained its lock");
        f.click();
        require(f.targeting.target() == entt::null, "A crashed target could be designated");
        f.entities.get<Aircraft>(target).crashed = false;
        f.click();
        f.move(target, {0,1200,-9000});
        f.update();
        require(f.targeting.target() == entt::null, "An out-of-range target retained its lock");
        f.click();
        require(f.targeting.target() == entt::null, "An out-of-range target could be designated");
        f.move(target, {0,1200,-1000});
        f.click();
        f.entities.destroy(target);
        f.update();
        require(f.targeting.target() == entt::null, "A destroyed entity retained its lock");

        const auto hidden = f.aircraft({0,-100,-1000});
        const auto aim = glm::normalize(f.entities.get<Transform>(hidden).position - f.camera.position());
        f.camera.lookAt(f.camera.position(), f.entities.get<Transform>(hidden).position);
        f.click(aim);
        require(f.targeting.target() == entt::null, "Targeting acquired an aircraft through terrain");
    }

    void telemetryAndHud()
    {
        Fixture f;
        const auto target = f.aircraft({0,1200,-1000});
        f.click();
        auto info = f.targeting.info(f.entities,f.own,f.physics,f.terrain);
        require(info && std::abs(info->range-1000) < 0.01f && std::abs(info->speed-50) < 0.01f &&
                std::abs(info->closingSpeed-30) < 0.01f, "Target range, speed, or closing speed is incorrect");
        require(std::abs(info->altitudeAgl-(1200-f.terrain.heightAt(0,-1000))) < 0.01f, "Target AGL altitude is incorrect");
        f.physics.setVelocity(target,{0,0,-100},glm::vec3{0});
        info = f.targeting.info(f.entities,f.own,f.physics,f.terrain);
        require(info && std::abs(info->closingSpeed+20) < 0.01f, "Opening target has the wrong closing-speed sign");

        FlightTargetHud hud;
        for (const auto dimensions : {glm::ivec2{800,600}, {1920,1080}, {520,600}})
        {
            UiCanvas canvas;
            hud.build(canvas,f.view(dimensions.x,dimensions.y),f.entities,f.own,info);
            const auto red = [](const UiVertex& vertex) { return vertex.color.r > 0.9f && vertex.color.g < 0.3f; };
            require(std::any_of(canvas.vertices().begin(),canvas.vertices().end(),red), "Locked target UI did not turn red");
            for (const auto& vertex : canvas.vertices())
                require(std::isfinite(vertex.position.x) && std::isfinite(vertex.position.y), "Target UI produced invalid geometry");
        }
        f.move(target,{0,1200,1000});
        info = f.targeting.info(f.entities,f.own,f.physics,f.terrain);
        UiCanvas canvas;
        hud.build(canvas,f.view(),f.entities,f.own,info);
        for (const auto& vertex : canvas.vertices())
            require(vertex.position.x >= 0 && vertex.position.x <= canvas.size().x &&
                    vertex.position.y >= 0 && vertex.position.y <= canvas.size().y, "Offscreen target indicator escaped the viewport");
        f.targeting.clear();
        require(!f.targeting.info(f.entities,f.own,f.physics,f.terrain), "Unlocked target retained telemetry");
    }
}

int main()
{
    try
    {
        acquisitionAndTracking();
        invalidAndOccludedTargets();
        telemetryAndHud();
        std::cout << "Target acquisition, tracking, release, telemetry, and red HUD passed\n";
        return EXIT_SUCCESS;
    }
    catch (const std::exception& error)
    {
        std::cerr << error.what() << '\n';
        return EXIT_FAILURE;
    }
}
