#include <cmath>
#include <cstdlib>
#include <exception>
#include <iostream>
#include <stdexcept>

#include "flight/aircraft_instance.h"
#include "terrain/airfield.h"
#include "terrain/terrain_collision.h"

namespace
{
    void require(bool condition, const char* message)
    {
        if (!condition) throw std::runtime_error(message);
    }

    struct RunwayFlight
    {
        Terrain terrain{42617u, false, true};
        entt::registry entities;
        PhysicsWorld physics{entities};
        TerrainCollision collision{entities, physics, terrain};
        AircraftInstance plane{entities, physics, terrain, nullptr, true, true};
        Aircraft& aircraft = plane.state();
        const std::size_t intactVoxels = plane.structure().count();

        BodyState body() const { return physics.bodyState(plane.entity()); }

        void frame()
        {
            collision.update();
            physics.update(2 * PhysicsWorld::fixedStep, [&](float seconds) {
                stepAircraft(physics, plane.entity(), aircraft, seconds);
                plane.beforeStep(seconds, &collision);
            }, [&] { plane.afterStep(); });
            plane.commitDamage();
        }

        void advance(int frames)
        {
            for (int i = 0; i < frames; ++i) frame();
        }

        void setupApproach(float height, float sink)
        {
            plane.reset();
            auto pose = plane.transform();
            pose.position.y += height;
            pose.rotation = glm::angleAxis(glm::radians(4.0f), glm::vec3{1, 0, 0});
            physics.resetBody(plane.entity(), pose, {0, -sink, -40}, glm::vec3{0});
            // The aim commands the nose: hold the approach attitude through the touchdown.
            aircraft.aim = pose.rotation * glm::vec3{0, 0, -1};
            aircraft.grounded = false;
        }
    };

    void parkTaxiAndTakeOff(RunwayFlight& flight)
    {
        auto& aircraft = flight.aircraft;
        require(aircraft.grounded && aircraft.throttle == 0 && flight.body().linearVelocity == glm::vec3{0},
                "Runway spawn was not parked at idle");
        flight.advance(60);
        require(aircraft.grounded && glm::length(flight.body().linearVelocity) < 0.05f,
                "Suspension did not settle at rest");
        require(std::abs(aircraft.telemetry.loadFactor - 1.0f) < 0.05f, "Suspension load was missing from ground telemetry");

        aircraft.throttle = 0.38f;
        flight.advance(90);
        aircraft.manualYaw = 1.0f;
        aircraft.keyboardSteering = true;
        flight.advance(130);
        const auto turnedNose = flight.body().transform.rotation * glm::vec3{0, 0, -1};
        require(aircraft.grounded && turnedNose.x > 0.4f, "Nose-wheel steering did not turn the aircraft while taxiing");

        flight.plane.reset();
        aircraft.throttle = 1.0f;
        for (int i = 0; i < 17 * 60 && flight.body().linearVelocity.z > -39.0f; ++i) flight.frame();
        require(aircraft.grounded && flight.body().linearVelocity.z <= -39.0f,
                "The aircraft did not reach rotation speed on the runway");
        aircraft.manualPitch = 1.0f;
        aircraft.keyboardSteering = true;
        // Release full elevator as soon as the nose reaches the climb attitude.
        const float climbPitch = std::sin(glm::radians(7.0f));
        for (int i = 0; i < 60 && (flight.body().transform.rotation * glm::vec3{0, 0, -1}).y < climbPitch; ++i)
            flight.frame();
        aircraft.manualPitch = 0.0f;
        aircraft.keyboardSteering = false;
        aircraft.aim = flight.body().transform.rotation * glm::vec3{0, 0, -1};
        for (int i = 0; i < 3 * 60 && flight.body().transform.position.y < Airfield::elevation + 4.0f; ++i) flight.frame();
        const auto lifted = flight.body();
        require(!aircraft.grounded && lifted.transform.position.y >= Airfield::elevation + 4.0f && lifted.linearVelocity.y > 0 &&
                Airfield::runway(lifted.transform.position.x, lifted.transform.position.z),
                "The aircraft did not climb off the runway before its end");
        require(aircraft.failedGear == 0 && flight.plane.structure().count() == flight.intactVoxels,
                "A normal taxi or takeoff damaged the aircraft");
    }

    void landAndBrake(RunwayFlight& flight, float height, float sink)
    {
        flight.setupApproach(height, sink);
        for (int i = 0; i < 3 * 60 && !flight.aircraft.grounded; ++i) flight.frame();
        require(flight.aircraft.grounded && flight.aircraft.failedGear == 0 && !flight.aircraft.crashed,
                "The gear did not support the runway touchdown");
        flight.aircraft.wheelBrake = true;
        flight.advance(12 * 60);
        const auto stopped = flight.body();
        require(flight.aircraft.grounded && glm::length(stopped.linearVelocity) < 0.2f &&
                Airfield::runway(stopped.transform.position.x, stopped.transform.position.z),
                "Wheel brakes did not stop the aircraft on the runway");
        require(flight.aircraft.failedGear == 0 && !flight.aircraft.crashed &&
                flight.plane.structure().count() == flight.intactVoxels,
                "A runway landing or braking run damaged the aircraft");
    }

    void hardLandingAndReset(RunwayFlight& flight)
    {
        flight.setupApproach(0.9f, 11.0f);
        flight.advance(60);
        require(flight.aircraft.failedGear == LandingGear::stockWheels && flight.aircraft.crashed &&
                flight.plane.structure().count() < flight.intactVoxels,
                "A hard landing did not overload the gear and damage the airframe");

        const glm::vec3 wheelPoint{Airfield::centerX, Airfield::elevation, Airfield::startZ + LandingGear::hubs[0].z};
        constexpr float cell = Terrain::destructionVoxelSize;
        const TerrainRemoval hole{static_cast<int>(std::floor(wheelPoint.x / cell)),
                                  static_cast<int>(std::floor(wheelPoint.z / cell)),
                                  static_cast<int>(wheelPoint.y / cell) - 1, static_cast<int>(wheelPoint.y / cell) - 1};
        const auto edited = flight.terrain.applyRemovals(std::span{&hole, 1});
        flight.collision.refresh(edited, true);
        flight.plane.reset();
        require(!flight.aircraft.crashed && flight.aircraft.failedGear == 0 &&
                flight.plane.structure().count() == flight.intactVoxels &&
                flight.body().transform.position.z < Airfield::startZ &&
                flight.terrain.heightAt(wheelPoint.x, wheelPoint.z) == Airfield::elevation - cell,
                "Runway restart did not repair the aircraft and avoid the persistent hole");
    }
}

int main()
{
    try
    {
        RunwayFlight flight;
        parkTaxiAndTakeOff(flight);
        landAndBrake(flight, 3.0f, 2.5f);
        landAndBrake(flight, 0.9f, 5.5f);
        hardLandingAndReset(flight);
        std::cout << "Runway start, taxi, takeoff, landing, brakes, gear failure, and restart passed\n";
        return EXIT_SUCCESS;
    }
    catch (const std::exception& error)
    {
        std::cerr << error.what() << '\n';
        return EXIT_FAILURE;
    }
}
