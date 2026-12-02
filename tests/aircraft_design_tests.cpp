#include <cmath>
#include <cstdlib>
#include <iostream>
#include <stdexcept>
#include <entt/entity/registry.hpp>
#include <glm/trigonometric.hpp>

#include "flight/aircraft_analysis.h"
#include "flight/aircraft_blueprint.h"
#include "flight/aircraft_structure.h"

// Designs built from scratch: the analysis and flight model must work from the voxels alone.
namespace
{
    void require(bool value, const char* message)
    {
        if (!value) throw std::runtime_error(message);
    }

    // Fills the cells whose centers lie between two points (inclusive).
    void fill(AircraftBlueprint& design, glm::vec3 low, glm::vec3 high, BlockType type, std::uint8_t group = 0, std::uint8_t color = 1)
    {
        const auto a = design.cellAt(low), b = design.cellAt(high);
        for (int z = a.z; z <= b.z; ++z)
            for (int y = a.y; y <= b.y; ++y)
                for (int x = a.x; x <= b.x; ++x)
                    if (!design.voxel({x, y, z})) design.setVoxel({x, y, z}, encodeVoxel(type, color), group);
    }

    void control(AircraftBlueprint& design, const char* name, ControlAxis axis, float degrees)
    {
        const auto index = design.addControl(name);
        require(index.has_value(), "Could not add a control group");
        design.control(*index).axes[static_cast<std::size_t>(axis)] = true;
        design.control(*index).maxDeflection = glm::radians(degrees);
    }

    // A small two-seat trainer: engine bay in the nose, straight wing, conventional tail.
    AircraftBlueprint trainer(bool noseEngine = true)
    {
        auto design = AircraftBlueprint::blank();
        control(design, "L AILERON", ControlAxis::roll, 25);
        control(design, "R AILERON", ControlAxis::roll, 25);
        control(design, "ELEVATOR", ControlAxis::pitch, 28);
        control(design, "RUDDER", ControlAxis::yaw, 28);
        if (noseEngine) fill(design, {-0.35f, -0.35f, -2.95f}, {0.35f, 0.35f, -1.75f}, BlockType::engine, 0, 2);
        else fill(design, {-0.35f, -0.35f, -2.95f}, {0.35f, 0.35f, -1.75f}, BlockType::frame, 0, 2);
        fill(design, {-0.25f, -0.25f, -1.65f}, {0.25f, 0.25f, 2.95f}, BlockType::frame);
        for (const float side : {-1.0f, 1.0f})
        {
            const auto span = [side](float a, float b) { return std::pair{std::min(a * side, b * side), std::max(a * side, b * side)}; };
            const auto [wingLow, wingHigh] = span(0.35f, 4.35f);
            fill(design, {wingLow, -0.15f, 0.25f}, {wingHigh, -0.05f, 0.45f}, BlockType::wing, 0, 3);
            const auto [aileronLow, aileronHigh] = span(2.35f, 4.35f);
            for (int z = design.cellAt({0, 0, 0.25f}).z; z <= design.cellAt({0, 0, 0.45f}).z; ++z)
                for (int y = design.cellAt({0, -0.15f, 0}).y; y <= design.cellAt({0, -0.05f, 0}).y; ++y)
                    for (int x = design.cellAt({aileronLow, 0, 0}).x; x <= design.cellAt({aileronHigh, 0, 0}).x; ++x)
                        design.setGroup({x, y, z}, side < 0 ? 1 : 2);
            fill(design, {wingLow, -0.15f, -0.85f}, {wingHigh, -0.05f, 0.15f}, BlockType::wing, 0, 3);
        }
        fill(design, {-1.55f, 0.05f, 2.35f}, {1.55f, 0.05f, 2.95f}, BlockType::stabilizer, 0, 2);
        fill(design, {-1.55f, 0.05f, 3.05f}, {1.55f, 0.05f, 3.35f}, BlockType::stabilizer, 3, 2);
        fill(design, {-0.05f, 0.35f, 2.25f}, {0.05f, 1.35f, 2.95f}, BlockType::stabilizer, 0, 2);
        fill(design, {-0.05f, 0.35f, 3.05f}, {0.05f, 1.35f, 3.35f}, BlockType::stabilizer, 4, 2);
        require(design.setSeat(design.cellAt({0.05f, 0.15f, -0.55f})), "Could not place the seat");
        if (noseEngine)
            require(design.addEngine({design.cellAt({0.05f, 0.05f, -2.95f}), {0, 0, -1}, {0, 0, -1}, EngineKind::propeller}),
                    "Could not mount the nose engine");
        require(design.addWheel({design.cellAt({0.05f, -0.35f, -2.45f}), 0.7f, true, false}) &&
                design.addWheel({design.cellAt({-1.25f, -0.15f, -0.25f}), 0.9f, false, true}) &&
                design.addWheel({design.cellAt({1.25f, -0.15f, -0.25f}), 0.9f, false, true}), "Could not mount the wheels");
        return design;
    }

    void analysis()
    {
        const auto design = trainer();
        const auto report = analyzeAircraft(design);
        for (const auto& warning : report.warnings) std::cout << "  trainer: " << warning << '\n';
        std::cout << "trainer: " << report.mass << " kg, wing " << report.wingArea << " m2, stall " << report.stallSpeed * 3.6f
                  << " km/h, margin " << report.staticMargin * 100 << "%, T/W " << report.thrustToWeight << ", trim "
                  << report.trimCommand.value_or(99) << ", authority " << report.authority.x << '/' << report.authority.y << '/'
                  << report.authority.z << '\n';
        require(report.flightReady && report.looseVoxels == 0, "The trainer is not ready to fly");
        require(report.mass > 300 && report.wingArea > 8 && report.span > 8.5f, "Trainer mass or wing figures are wrong");
        require(report.neutralPoint && report.staticMargin > 0.05f && report.staticMargin < 0.8f, "Trainer is not statically stable");
        require(report.trimCommand && std::abs(*report.trimCommand) < 0.9f, "Trainer cannot trim for level flight");
        require(report.authority.x > 0.5f && report.authority.y > 2 && report.authority.z > 0.15f, "Trainer lacks control authority");
        require(report.controls.size() == 4 && report.controls[0].mix.y == -report.controls[1].mix.y && report.controls[0].mix.y != 0,
                "Mirrored ailerons did not get opposite roll directions");
        require(report.controls[2].mix.x != 0 && report.controls[3].mix.z != 0, "Elevator or rudder lost its axis");
        require(report.engines.size() == 1 && report.engines[0].rating > 0.3f && report.thrustToWeight > 0.25f,
                "Nose engine blocks did not power the engine");
        // Moving weight aft reduces the static margin.
        auto tailHeavy = design;
        fill(tailHeavy, {-0.15f, -0.15f, 2.55f}, {0.15f, 0.15f, 2.95f}, BlockType::frame);
        tailHeavy.forEachVoxel([&](glm::ivec3 cell, std::uint8_t voxel, std::uint8_t group) {
            const auto p = tailHeavy.center(cell);
            if (group == 0 && voxelBlock(voxel) == BlockType::frame && p.z > 2.5f && std::abs(p.x) < 0.3f && std::abs(p.y) < 0.3f)
                tailHeavy.setVoxel(cell, encodeVoxel(BlockType::ballast, 4));
        });
        const auto aft = analyzeAircraft(tailHeavy);
        require(aft.centerOfMass.z > report.centerOfMass.z + 0.05f && aft.staticMargin < report.staticMargin - 0.03f,
                "Tail ballast did not move the CG aft and reduce the margin");
    }

    void flight()
    {
        const auto design = trainer();
        AircraftStructure structure(&design);
        entt::registry entities;
        PhysicsWorld physics(entities);
        const auto entity = entities.create();
        const Transform start{{0, 1000, 0}, glm::angleAxis(glm::radians(2.0f), glm::vec3{1, 0, 0})};
        entities.emplace<Transform>(entity, start);
        Aircraft aircraft;
        structure.updateAircraft(aircraft);
        physics.attachCompound(entity, structure.colliders(), structure.mass(), {.damping = 0});
        physics.resetBody(entity, start, {0, 0, -50}, glm::vec3{0});
        aircraft.throttle = aircraft.enginePower = 0.8f;
        aircraft.aim = {0, 0, -1};
        const auto run = [&](float seconds) {
            for (int step = 0; step < static_cast<int>(seconds * 120); ++step)
            {
                physics.update(PhysicsWorld::fixedStep, [&](float dt) { stepAircraft(physics, entity, aircraft, dt); });
                const auto body = physics.bodyState(entity);
                require(std::isfinite(body.transform.position.y) && glm::length(body.angularVelocity) < 3,
                        "The trainer became unstable");
                require(!aircraft.telemetry.stalled, "The trainer stalled in gentle flight");
            }
        };
        run(30);
        auto body = physics.bodyState(entity);
        std::cout << "trainer level flight: altitude " << body.transform.position.y << " m, speed "
                  << glm::length(body.linearVelocity) << " m/s, climb " << body.linearVelocity.y << " m/s\n";
        require(std::abs(body.transform.position.y - 1000) < 80 && std::abs(body.linearVelocity.y) < 3,
                "The trainer did not hold level flight");
        const float heading = glm::radians(40.0f);
        aircraft.aim = {std::sin(heading), 0, -std::cos(heading)};
        run(20);
        body = physics.bodyState(entity);
        const auto track = glm::normalize(body.linearVelocity);
        const float reached = std::atan2(track.x, -track.z);
        std::cout << "trainer turn: heading " << glm::degrees(reached) << " deg\n";
        require(std::abs(reached - heading) < glm::radians(6.0f) && std::abs(body.transform.position.y - 1000) < 150,
                "The trainer did not turn onto the aimed heading");
    }

    void twinEngines()
    {
        auto design = trainer(false);
        for (const float side : {-1.0f, 1.0f})
        {
            // Pods hang under the wing's leading edge.
            fill(design, {side * 1.85f - 0.2f, -0.45f, -1.45f}, {side * 1.85f + 0.2f, -0.25f, -0.65f}, BlockType::engine, 0, 4);
            require(design.addEngine({design.cellAt({side * 1.85f, -0.35f, -1.45f}), {0, 0, -1}, {0, 0, -1}, EngineKind::propeller}),
                    "Could not mount a wing engine");
        }
        const auto report = analyzeAircraft(design);
        require(report.flightReady && report.engines.size() == 2 && std::abs(report.thrustMoment.y) < 1.0f,
                "Twin engines are not symmetric");
        AircraftStructure structure(&design);
        Aircraft aircraft;
        structure.updateAircraft(aircraft);
        aircraft.enginePower = 1;
        aircraft.keyboardSteering = true;
        const BodyState body{{{0, 500, 0}}, {0, 0, -45}, {0, 0, 0}, report.centerOfMass};
        std::array<float, 2> yaw{};
        for (std::size_t failed = 0; failed < 2; ++failed)
        {
            auto damaged = aircraft;
            damaged.aero.engines[failed].health = 0;
            damaged.aero.controls.clear(); // Only the thrust and airframe moments.
            yaw[failed] = calculateFlightForces(body, damaged, 0).torque.y;
        }
        require(yaw[0] * yaw[1] < 0 && std::abs(yaw[0]) > 100, "Losing one engine did not yaw toward it");
        // With the left engine dead the right one pushes the nose left: a positive moment about +Y.
        require(yaw[0] > 0, "Losing the left engine did not yaw the nose toward it");
    }

    void vTail()
    {
        auto design = trainer();
        design.forEachVoxel([&](glm::ivec3 cell, std::uint8_t, std::uint8_t) {
            if (design.center(cell).z > 2.2f && design.center(cell).y > 0.0f) design.setVoxel(cell, 0);
        });
        // Two 45 degree planes, stepped one cell up per cell out.
        for (int i = 0; i < 12; ++i)
            for (const float side : {-1.0f, 1.0f})
                fill(design, {side * (0.25f + 0.1f * i), 0.05f + 0.1f * i, 2.35f}, {side * (0.25f + 0.1f * i), 0.05f + 0.1f * i, 3.25f},
                     BlockType::stabilizer);
        AeroModel model;
        AircraftAnalysis::liftingSurfaces(AircraftAnalysis::designVoxels(design), AircraftBlueprint::cellSize, model);
        int tilted = 0;
        for (const auto& strip : model.strips)
            if (strip.center.z > 2.2f && std::abs(strip.normal.x) > 0.4f && std::abs(strip.normal.y) > 0.4f) ++tilted;
        require(tilted >= 2, "V-tail panels were not recognized as tilted surfaces");
    }
}

int main()
{
    try
    {
        analysis();
        flight();
        twinEngines();
        vTail();
        std::cout << "Custom designs analyze, trim, fly, turn, and respond to engine loss\n";
        return EXIT_SUCCESS;
    }
    catch (const std::exception& error)
    {
        std::cerr << error.what() << '\n';
        return EXIT_FAILURE;
    }
}
