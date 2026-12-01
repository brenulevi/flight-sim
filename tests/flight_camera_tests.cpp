#include <cmath>
#include <cstdlib>
#include <iostream>
#include <stdexcept>

#include "flight/flight_camera.h"
#include "flight/flight_model.h"
#include "terrain/terrain.h"

namespace
{
    void require(bool value, const char* message)
    {
        if (!value) throw std::runtime_error(message);
    }

    void orbitAndReturn()
    {
        Terrain terrain(42617u);
        PerspectiveCamera view(glm::radians(64.0f), 1, 16000);
        FlightCamera camera(terrain, view);
        Aircraft aircraft;
        Transform pose{{0,1000,0}};
        camera.resetChase(aircraft.aim);
        camera.updateChase(pose, aircraft, {}, 0);
        const auto originalEye = view.position();
        const auto originalAim = aircraft.aim;
        camera.updateLookAround(true, 1.0f/60, {600,-150});
        camera.updateChase(pose, aircraft, {}, 1.0f/60);
        require(glm::distance(view.position(), originalEye) > 25, "Free look did not orbit the airplane");
        require(glm::distance(camera.steeringCamera().position(), originalEye) < 0.001f,
                "Free look changed the steering camera frame");
        require(aircraft.aim == originalAim, "Orbit camera changed the aircraft aim");

        const auto orbitEye = view.position();
        const glm::vec3 travel{100,25,-80};
        pose.position += travel;
        camera.updateChase(pose, aircraft, {}, 1.0f/60);
        require(glm::distance(view.position(), orbitEye + travel) < 0.001f,
                "Free look stopped following the airplane's position");
        camera.updateLookAround(false, 1.0f/60, {500,500});
        camera.updateChase(pose, aircraft, {}, 1.0f/60);
        require(glm::distance(view.position(), camera.steeringCamera().position()) > 1,
                "Free look snapped back instead of returning smoothly");
        for (int frame=0; frame<90; ++frame)
        {
            camera.updateLookAround(false, 1.0f/60, {});
            camera.updateChase(pose, aircraft, {}, 1.0f/60);
        }
        require(glm::distance(view.position(), originalEye + travel) < 0.001f,
                "Camera failed to return to its chase position after free look");
        camera.updateLookAround(true, 0, {500,200});
        camera.resetChase(aircraft.aim);
        camera.updateChase(pose, aircraft, {}, 0);
        require(glm::distance(view.position(), camera.steeringCamera().position()) < 0.001f,
                "Restart retained a free-look offset");
    }

    void terrainAndExtremeMotion()
    {
        Terrain terrain(42617u);
        PerspectiveCamera view(glm::radians(64.0f), 1, 16000);
        FlightCamera camera(terrain, view);
        Aircraft aircraft;
        Transform pose{{0,terrain.heightAt(0,0)+6,0}};
        for (const glm::vec2 mouse : {glm::vec2{100000,100000}, {-200000,-200000}})
        {
            camera.updateLookAround(true, 1.0f/60, mouse);
            camera.updateChase(pose, aircraft, {}, 1.0f/60);
            const auto eye = view.position();
            require(eye.y >= terrain.heightAt(eye.x,eye.z)+2.99f, "Orbit camera entered the terrain");
            for (int column=0; column<4; ++column) for (int row=0; row<4; ++row)
                require(std::isfinite(view.view()[column][row]), "Extreme free-look motion produced an invalid camera");
        }
    }

    void zoomCycle()
    {
        Terrain terrain(42617u);
        PerspectiveCamera view(glm::radians(64.0f), 1, 16000);
        FlightCamera camera(terrain, view);
        Aircraft aircraft;
        Transform pose{{0,1000,0}};
        camera.resetChase(aircraft.aim);
        camera.updateChase(pose, aircraft, {}, 0);
        const auto originalEye = view.position();
        const auto originalAim = aircraft.aim;
        const auto normalProjection = view.projection(16.0f/9);
        const glm::vec4 target{100,1050,-1000,1};
        const auto normalClip = normalProjection * view.view() * target;
        const auto normalNdc = glm::vec2{normalClip} / normalClip.w;
        for (const float zoom : {1.5f, 2.5f, 1.0f, 1.5f})
        {
            camera.cycleZoom();
            camera.updateChase(pose, aircraft, {}, 0);
            const auto projection = view.projection(16.0f/9);
            const auto clip = projection * view.view() * target;
            require(glm::length(glm::vec2{clip}/clip.w - normalNdc*zoom) < 0.0001f,
                    "Camera zoom did not magnify the target by the requested factor");
            require(std::abs(projection[0][0] - camera.steeringCamera().projection(16.0f/9)[0][0]) < 0.0001f,
                    "Zoom left mouse steering at a different field of view");
            require(view.position() == originalEye && aircraft.aim == originalAim && camera.flying(),
                    "Zoom changed the camera position, flight target, or flight mode");
            require(projection[2] == normalProjection[2] && projection[3] == normalProjection[3],
                    "Zoom changed the camera clipping planes");
        }
        camera.updateLookAround(true, 0, {200,100});
        camera.updateChase(pose, aircraft, {}, 0);
        require(std::abs(view.projection(1)[1][1] / normalProjection[1][1] - 1.5f) < 0.0001f,
                "Looking around reset the selected zoom");

        const auto orbitEye = view.position();
        camera.setAimZoom(true);
        require(std::abs(view.projection(1)[1][1] / normalProjection[1][1] - 4.0f) < 0.0001f &&
                std::abs(camera.steeringCamera().projection(1)[1][1] / normalProjection[1][1] - 4.0f) < 0.0001f,
                "Aiming zoom did not magnify both the view and the steering projection");
        require(view.position() == orbitEye && aircraft.aim == originalAim, "Aiming zoom moved the camera or flight target");
        camera.setAimZoom(false);
        require(std::abs(view.projection(1)[1][1] / normalProjection[1][1] - 1.5f) < 0.0001f,
                "Releasing aiming zoom did not restore the selected V zoom");
        camera.setAimZoom(true);
        camera.cycleZoom();
        require(std::abs(view.projection(1)[1][1] / normalProjection[1][1] - 4.0f) < 0.0001f,
                "Cycling V while aiming cancelled the aiming zoom");
        camera.setAimZoom(false);
        require(std::abs(view.projection(1)[1][1] / normalProjection[1][1] - 2.5f) < 0.0001f,
                "Releasing aiming zoom did not restore the V zoom chosen while aiming");
    }
}

int main()
{
    try
    {
        orbitAndReturn();
        terrainAndExtremeMotion();
        zoomCycle();
        std::cout << "Free-look orbit, steering, smooth return, terrain clearance, and camera zoom passed\n";
        return EXIT_SUCCESS;
    }
    catch (const std::exception& error)
    {
        std::cerr << error.what() << '\n';
        return EXIT_FAILURE;
    }
}
