#include <cmath>
#include <cstdlib>
#include <iostream>
#include <stdexcept>
#include <entt/entity/registry.hpp>
#include <glm/trigonometric.hpp>

#include "flight/aircraft_analysis.h"
#include "flight/aircraft_blueprint.h"
#include "flight/aircraft_instance.h"
#include "flight/aircraft_structure.h"
#include "terrain/terrain.h"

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

    void loadoutCapacityAndFuel()
    {
        auto design = trainer();
        const auto capacity = design.loadoutCapacity();
        const auto stock = AircraftBlueprint::stock().loadoutCapacity();
        require(capacity.fuelLiters > 0 && capacity.fuelLiters < stock.fuelLiters &&
                capacity.maxRounds(AircraftAmmo::standard) > 0 &&
                capacity.maxRounds(AircraftAmmo::standard) < stock.maxRounds(AircraftAmmo::standard),
                "A smaller airframe did not have smaller storage limits");
        require(capacity.maxRounds(AircraftAmmo::heavy) < capacity.maxRounds(AircraftAmmo::standard) &&
                capacity.maxRounds(AircraftAmmo::light) > capacity.maxRounds(AircraftAmmo::standard),
                "Ammunition types did not have different space requirements");
        design.setLoadout({AircraftAmmo::heavy, capacity.maxRounds(AircraftAmmo::heavy) + 1, capacity.fuelLiters + 1});
        require(capacity.loadedRounds(design.layout().loadout) == capacity.maxRounds(AircraftAmmo::heavy) &&
                capacity.loadedFuel(design.layout().loadout) == capacity.fuelLiters,
                "A requested loadout exceeded the current airframe capacity");

        design.setLoadout({AircraftAmmo::light, 40, 7});
        Terrain terrain(42617u);
        entt::registry entities;
        PhysicsWorld physics(entities);
        AircraftInstance aircraft(entities, physics, terrain, nullptr, true, false, &design);
        auto& state = aircraft.state();
        const float dryMass = aircraft.structure().mass();
        const float startingMass = dryMass + 5.6f;
        const auto bodyMass = [&] { return 1.0f / physics.massProperties(aircraft.entity()).inverseMass; };
        require(state.fuelLiters == 7.0, "A test flight did not start with the authored fuel load");
        require(std::abs(state.currentMass - startingMass) < 0.001f && std::abs(bodyMass() - startingMass) < 0.001f,
                "The starting fuel was missing from simulation mass");
        const auto initialTime = state.fuelEnduranceSeconds();
        require(initialTime && *initialTime > 0.0, "A running engine did not give a time-to-empty estimate");
        state.enginePower *= 0.5f;
        require(std::abs(state.fuelEnduranceSeconds().value_or(0.0) - 2.0 * *initialTime) < 0.001,
                "The time-to-empty estimate did not respond to engine power");
        state.enginePower = 0.0f;
        require(!state.fuelEnduranceSeconds(), "A stopped engine showed a countdown");
        state.enginePower = state.throttle;
        const auto step = [&] { physics.update(PhysicsWorld::fixedStep, [&](float dt) { aircraft.stepMovement(dt); }); };
        const auto inertiaTrace = [&] {
            const auto inertia = physics.massProperties(aircraft.entity()).inverseInertia;
            return inertia[0][0] + inertia[1][1] + inertia[2][2];
        };
        const float initialInverseInertia = inertiaTrace();
        for (int i = 0; i < 120; ++i) step();
        require(state.fuelLiters < 7.0 && state.enginePower > 0 && state.fuelEnduranceSeconds() < initialTime &&
                state.currentMass < startingMass && std::abs(bodyMass() - state.currentMass) < 0.001f,
                "Fuel burn did not reduce loaded mass and time to empty");
        state.fuelLiters = 0.000001;
        step();
        require(state.fuelLiters == 0.0 && state.enginePower == 0.0f && state.fuelEnduranceSeconds() == 0.0,
                "Running out of fuel did not cut engine power and end the countdown");
        require(std::abs(state.currentMass - dryMass) < 0.001f && std::abs(bodyMass() - dryMass) < 0.001f &&
                std::abs(inertiaTrace() / initialInverseInertia - startingMass / dryMass) < 0.001f,
                "The empty aircraft did not return to its dry mass and inertia");
        aircraft.reset();
        require(state.fuelLiters == 7.0 && std::abs(bodyMass() - startingMass) < 0.001f,
                "Restart did not restore the starting fuel and loaded mass");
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

        design.engine(1).kind = EngineKind::jet;
        design.forEachVoxel([&](glm::ivec3 cell, std::uint8_t material, std::uint8_t group) {
            if (design.center(cell).x > 0 && voxelBlock(material) == BlockType::engine)
                design.setVoxel(cell, encodeVoxel(BlockType::frame, voxelColor(material)), group);
        });
        design.setLoadout({AircraftAmmo::standard, {}, 7});
        Terrain terrain(42617u);
        entt::registry entities;
        PhysicsWorld physics(entities);
        AircraftInstance target(entities, physics, terrain, nullptr, true, false, &design);
        const auto rotation = glm::angleAxis(glm::radians(115.0f), glm::vec3{0, 1, 0});
        physics.resetBody(target.entity(), {{12, 1000, 25}, rotation}, {6, 0, -3}, {});
        const auto hit = [&](glm::vec3 start, glm::vec3 end) {
            const auto body = physics.bodyState(target.entity());
            const auto worldPoint = [&](glm::vec3 point) { return body.transform.position + body.transform.rotation * point; };
            start = worldPoint(start);
            end = worldPoint(end);
            const auto contact = target.traceProjectile(start, end, body, body);
            if (!contact) return false;
            target.projectileImpact(glm::mix(start, end, contact->fraction), contact->normal,
                                    body.linearVelocity + 800.0f * glm::normalize(end - start), 0.01f, 0.18f);
            target.commitDamage();
            return true;
        };

        auto& state = target.state();
        require(hit({-2, 0, 0.6f}, {0, 0, 0.6f}) && state.leakingEngines == 0,
                "An ordinary airframe hit punctured fuel");
        const auto intact = target.structure().count();
        const auto left = target.structure().engines()[0].mount;
        require(!hit(left + glm::vec3{0.52f, 0, -2}, left + glm::vec3{0.52f, 0, -0.7f}) && state.leakingEngines == 0,
                "A shot through only the propeller blade punctured fuel");
        require(hit(left + glm::vec3{0, 0, -2}, left + glm::vec3{0, 0, -0.4f}) &&
                    state.leakingEngines == 1 && target.structure().count() == intact,
                "A shot into the prop engine housing did not puncture its fuel line");
        const double oneLeak = state.fuelLeakLitersPerSecond();
        require(hit(left + glm::vec3{-1, 0, 0.45f}, left + glm::vec3{0, 0, 0.45f}) &&
                    state.leakingEngines == 1 && state.fuelLeakLitersPerSecond() == oneLeak && target.structure().count() < intact,
                "An engine core hit changed the wrong leak or duplicated an existing leak");
        const auto right = target.structure().engines()[1].mount;
        require(target.structure().engineCore(1) == 0 && hit(right + glm::vec3{0, 0, -2}, right + glm::vec3{0, 0, -0.6f}) &&
                    state.leakingEngines == 3 && state.fuelLeakLitersPerSecond() == 2.0 * oneLeak,
                "The second engine did not leak independently of its mounting material");

        state.throttle = state.enginePower = 0;
        require(state.fuelEnduranceSeconds() && std::abs(*state.fuelEnduranceSeconds() - 7.0 / (2.0 * oneLeak)) < 0.001,
                "The fuel countdown ignored leaks at idle");
        target.stepMovement(PhysicsWorld::fixedStep);
        require(std::abs(*state.fuelLiters - (7.0 - 2.0 * oneLeak * PhysicsWorld::fixedStep)) < 0.001 &&
                std::abs(1.0f / physics.massProperties(target.entity()).inverseMass - state.loadedMass()) < 0.001f,
                "Leaking fuel did not reduce fuel and physics mass together");
        state.fuelLiters = 0.001;
        state.throttle = 1;
        target.stepMovement(PhysicsWorld::fixedStep);
        require(state.fuelLiters == 0.0 && state.enginePower == 0.0f && state.fuelLeakLitersPerSecond() == 0.0,
                "A drained tank did not stop leaking and cut engine power");
        target.reset();
        require(state.fuelLiters == 7.0 && state.leakingEngines == 0, "Restart did not refill and repair the fuel system");
    }

    void mountedRotations()
    {
        auto design = trainer();
        const auto tilt = glm::angleAxis(glm::radians(35.0f), glm::vec3{1, 0, 0});
        const auto engineTurn = glm::angleAxis(glm::radians(50.0f), glm::vec3{0, 1, 0});
        const auto wheelTurn = glm::angleAxis(glm::half_pi<float>(), glm::vec3{0, 0, 1});
        const auto baselineVoxels = design.count();
        design.control(2).rotation = tilt;
        design.engine(0).rotation = engineTurn;
        design.wheel(0).rotation = wheelTurn;

        Terrain terrain(42617u);
        entt::registry entities;
        PhysicsWorld physics(entities);
        AircraftInstance aircraft(entities, physics, terrain, nullptr, true, false, &design);
        const auto& structure = aircraft.structure();
        const auto& state = aircraft.state();
        require(structure.count() == baselineVoxels && structure.controlRotation(3, {}) == tilt &&
                    structure.controlRotation(3, {1, 0, 0}) != tilt,
                "The control rotation changed the voxel grid or lost the animated deflection");
        require(std::ranges::any_of(state.aero.strips, [&](const AeroStrip& strip) {
                    return strip.control == 2 && glm::distance(strip.normal, tilt * glm::vec3{0, 1, 0}) < 0.01f;
                }) && std::ranges::any_of(structure.colliders(), [&](const BoxCollider& box) { return box.rotation == tilt; }),
                "The elevator neutral rotation did not reach lift or collision geometry");

        const auto& wheel = design.layout().wheels[0];
        require(glm::distance(state.gearHubs[0], design.mountPosition(wheel.cell) + wheelTurn * glm::vec3{0, -wheel.strut, 0}) < 0.001f &&
                    std::abs(LandingGear::tireGroundReach(state, 0, neutralPartRotation) - LandingGear::tireHalfWidth) < 0.001f,
                "Rotating the wheel did not update its hub and tire contact");
        const auto& engine = design.layout().engines[0];
        require(glm::distance(state.aero.engines[0].direction, engineTurn * engine.direction) < 0.001f,
                "Rotating the engine did not turn its thrust");
        const auto body = physics.bodyState(aircraft.entity());
        const auto mount = AirplaneMesh::engineTransform(design.mountPosition(engine.cell), engine);
        const auto worldPoint = [&](glm::vec3 point) {
            return body.transform.position + body.transform.rotation * (mount.position + mount.rotation * point);
        };
        require(aircraft.traceProjectile(worldPoint({0, 0, -1.6f}), worldPoint({0, 0, -0.42f}), body, body).has_value(),
                "The housing hitbox did not rotate with the engine");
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
        loadoutCapacityAndFuel();
        analysis();
        flight();
        twinEngines();
        mountedRotations();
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
