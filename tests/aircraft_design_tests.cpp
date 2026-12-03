#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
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

    std::uint8_t model(std::string_view name)
    {
        const auto found = std::ranges::find(moduleModels, name, &ModuleModel::name);
        require(found != moduleModels.end(), "Unknown module model");
        return static_cast<std::uint8_t>(found - moduleModels.begin());
    }

    // Clears the structure in a module's box, then places it with its lowest corner at a point.
    void module(AircraftBlueprint& design, std::string_view name, glm::ivec3 corner)
    {
        const ModuleMount mount{model(name), corner};
        const auto size = mount.size();
        for (int z = 0; z < size.z; ++z)
            for (int y = 0; y < size.y; ++y)
                for (int x = 0; x < size.x; ++x) design.setVoxel(corner + glm::ivec3{x, y, z}, 0);
        require(design.addModule(mount), "Could not place a module");
    }

    // The cell x that mirrors a box starting at low.x with this width across the centerline.
    int mirroredLow(const AircraftBlueprint& design, int low, int width)
    {
        return 2 * design.cellAt({AircraftBlueprint::cellSize * 0.5f, 0, 0}).x - (low + width);
    }

    void control(AircraftBlueprint& design, const char* name, ControlAxis axis, float degrees)
    {
        const auto index = design.addControl(name);
        require(index.has_value(), "Could not add a control group");
        design.control(*index).axes[static_cast<std::size_t>(axis)] = true;
        design.control(*index).maxDeflection = glm::radians(degrees);
    }

    // A small trainer: engine in the nose, pilot, tank and ammunition in the fuselage,
    // straight wing, conventional tail.
    AircraftBlueprint trainer(bool noseEngine = true)
    {
        auto design = AircraftBlueprint::blank();
        control(design, "L AILERON", ControlAxis::roll, 25);
        control(design, "R AILERON", ControlAxis::roll, 25);
        control(design, "ELEVATOR", ControlAxis::pitch, 28);
        control(design, "RUDDER", ControlAxis::yaw, 28);
        fill(design, {-0.35f, -0.35f, -2.95f}, {0.35f, 0.35f, -1.75f}, BlockType::frame, 0, 2);
        if (noseEngine) module(design, "INLINE 6", design.cellAt({-0.25f, -0.25f, -2.95f}));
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
        module(design, "PILOT", design.cellAt({-0.15f, -0.15f, -0.75f}));
        module(design, "TANK M", design.cellAt({-0.15f, -0.15f, 0.05f}));
        module(design, "AMMO M", design.cellAt({-0.15f, -0.15f, 0.85f}));
        if (noseEngine)
            require(design.addPropeller({design.cellAt({0.05f, 0.05f, -2.95f}), {0, 0, -1}, {0, 0, -1}}),
                    "Could not mount the nose propeller");
        require(design.addWheel({design.cellAt({0.05f, -0.35f, -2.45f}), 0.7f, true, false}) &&
                design.addWheel({design.cellAt({-1.25f, -0.15f, -0.25f}), 0.9f, false, true}) &&
                design.addWheel({design.cellAt({1.25f, -0.15f, -0.25f}), 0.9f, false, true}), "Could not mount the wheels");
        return design;
    }

    void pylonsAndLoadout()
    {
        const auto& stock = AircraftBlueprint::stock();
        const AircraftStructure stockStructure;
        const auto& stockPylons = stock.layout().pylons;
        require(stockPylons.size() == 6, "Stock airplane lost its three pylon pairs");
        for (std::size_t index = 0; index < stockPylons.size(); ++index)
            require(stockStructure.pylonPosition(index).has_value(), "Stock pylon lacked supporting structure");

        auto design = AircraftBlueprint::blank();
        const glm::ivec3 cell{40, 30, 50};
        require(!design.addPylon({cell}), "Pylon was mounted on an empty voxel");
        design.setVoxel(cell, encodeVoxel(BlockType::wing, 1));
        require(design.addPylon({cell}) && !design.addPylon({cell}), "Pylon installation did not enforce a unique anchor");
        require(design.setPylonBomb(0, BombType::heavy), "Pylon bomb selection failed");
        const auto snapshot = design.snapshot();
        const auto path = std::filesystem::temp_directory_path() / "mine-flight-test-pylon-loadout.wings";
        design.save(path);
        const auto loaded = AircraftBlueprint::load(path);
        std::filesystem::remove(path);
        require(loaded.snapshot() == snapshot, "Pylon loadout did not survive saving and loading");
        design.setVoxel(cell - glm::ivec3{0, 1, 0}, encodeVoxel(BlockType::wing, 1));
        require(design.layout().pylons.empty(), "Covering an underside left an invalid pylon");
        design.restore(snapshot);
        design.setVoxel(cell, 0);
        require(design.layout().pylons.empty(), "Erasing the anchor left an unsupported pylon");
    }

    void loadoutCapacityAndFuel()
    {
        auto design = trainer();
        const auto capacity = design.loadoutCapacity();
        require(capacity.fuelLiters == 85 && capacity.maxRounds(AircraftAmmo::standard) == 600,
                "The tank and ammunition box did not set the storage limits");
        auto bigger = design;
        module(bigger, "TANK S", bigger.cellAt({-0.15f, -0.15f, 1.65f}));
        module(bigger, "AMMO S", bigger.cellAt({-0.15f, -0.15f, 2.15f}));
        require(bigger.loadoutCapacity().fuelLiters == 125 && bigger.loadoutCapacity().maxRounds(AircraftAmmo::standard) == 900,
                "Another tank and box did not add to the storage limits");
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
        require(report.propellers.size() == 1 && report.enginePower == 160000.0f && report.propellers[0].power == 160000.0f &&
                report.thrustToWeight > 0.25f, "The nose engine did not power the propeller");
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
        // Pods hang under the wing's leading edge, each with its own propeller.
        const auto left = design.cellAt({-2.1f, -0.55f, -1.45f});
        for (const int x : {left.x, mirroredLow(design, left.x, 6)})
        {
            const glm::ivec3 corner{x, left.y, left.z};
            module(design, "FLAT 4", corner);
            // The cells beside the pod's middle mirror each other.
            const int middle = x == left.x ? 3 : 2;
            require(design.addPropeller({corner + glm::ivec3{middle, 2, 0}, {0, 0, -1}, {0, 0, -1}}), "Could not mount a wing propeller");
        }
        const auto report = analyzeAircraft(design);
        require(report.flightReady && report.propellers.size() == 2 && report.enginePower == 180000.0f &&
                    report.propellers[0].power == 90000.0f && std::abs(report.thrustMoment.y) < 1.0f,
                "Twin engines are not symmetric or do not share their power");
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
        require(yaw[0] * yaw[1] < 0 && std::abs(yaw[0]) > 100, "Losing one propeller did not yaw toward it");
        // With the left propeller gone the right one pushes the nose left: a positive moment about +Y.
        require(yaw[0] > 0, "Losing the left propeller did not yaw the nose toward it");

        // A second tank behind the ammunition box.
        module(design, "TANK S", design.cellAt({-0.15f, -0.15f, 1.65f}));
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
        require(hit({-3, 1, -0.3f}, {-3, -1, -0.3f}) && state.leakingTanks == 0, "An ordinary wing hit punctured fuel");
        const auto tank = [&](std::size_t index) {
            std::size_t seen = 0;
            for (std::size_t i = 0; i < design.layout().modules.size(); ++i)
                if (design.layout().modules[i].kind() == ModuleKind::fuel && seen++ == index) return target.structure().moduleCenter(i);
            throw std::runtime_error("Missing tank");
        };
        // Shots pass above the wing, which meets the fuselage at y = 0.
        const auto first = tank(0) + glm::vec3{0, 0.1f, 0};
        require(hit(first + glm::vec3{-2, 0, 0}, first) && state.leakingTanks == 1, "A shot into the tank did not puncture it");
        const double oneLeak = state.fuelLeakLitersPerSecond();
        require(oneLeak > 0 && hit(first + glm::vec3{-2, 0.05f, 0.1f}, first + glm::vec3{0, 0.05f, 0.1f}) && state.leakingTanks == 1 &&
                    state.fuelLeakLitersPerSecond() == oneLeak, "A second hit on a leaking tank duplicated the leak");
        const auto second = tank(1) + glm::vec3{0, 0.1f, 0};
        require(hit(second + glm::vec3{2, 0, 0}, second) && state.leakingTanks == 3 && state.fuelLeakLitersPerSecond() == 2.0 * oneLeak,
                "The second tank did not leak independently");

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
        require(state.fuelLiters == 7.0 && state.leakingTanks == 0, "Restart did not refill and repair the fuel system");
    }

    void mountedRotations()
    {
        auto design = trainer();
        const auto tilt = glm::angleAxis(glm::radians(35.0f), glm::vec3{1, 0, 0});
        const auto engineTurn = glm::angleAxis(glm::radians(50.0f), glm::vec3{0, 1, 0});
        const auto wheelTurn = glm::angleAxis(glm::half_pi<float>(), glm::vec3{0, 0, 1});
        const auto baselineVoxels = design.count();
        design.control(2).rotation = tilt;
        design.propeller(0).rotation = engineTurn;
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
        const auto& propeller = design.layout().propellers[0];
        require(glm::distance(state.aero.engines[0].direction, engineTurn * propeller.direction) < 0.001f,
                "Rotating the propeller did not turn its thrust");
    }

    void modules()
    {
        auto design = trainer();
        const auto& layout = design.layout();
        const auto pilot = layout.modules[*layout.pilot()];
        require(!design.addModule({model("PILOT"), design.cellAt({-0.15f, 0.65f, -0.75f})}), "A second pilot was accepted");
        require(!design.addModule({model("TANK S"), pilot.cell}), "A module overlapped another");
        require(!design.addModule({model("TANK S"), design.cellAt({-0.15f, -0.15f, 2.15f})}), "A module overlapped the structure");
        require(!design.setVoxel(pilot.cell, encodeVoxel(BlockType::frame, 1)) && !design.setVoxel(pilot.cell, 0) &&
                    !design.setVoxel(design.cellAt({0, 2, 0}), encodeVoxel(BlockType::engine, 1)) && !design.setGroup(pilot.cell, 1),
                "Voxel edits changed a module or painted a module block");
        require(design.seat() == pilot.cell + pilot.size() / 2, "The seat is not at the middle of the pilot");

        // A turned module swaps its extent; a free tank beside the fuselage fits.
        const ModuleMount turned{model("TANK L"), design.cellAt({1.0f, 0.65f, 0.05f}), 1};
        require(turned.size() == glm::ivec3{8, 5, 6} && design.addModule(turned), "A turned tank did not fit its box");
        require(design.loadoutCapacity().fuelLiters == 295 && design.removeModule(layout.modules.size() - 1) &&
                    !design.voxel(turned.cell) && design.loadoutCapacity().fuelLiters == 85,
                "Removing a tank did not clear its cells and capacity");

        // Two propellers split the power; damage to the engine reduces it.
        require(design.addPropeller({design.cellAt({0.25f, 0.05f, -1.05f}), {1, 0, 0}, {1, 0, 0}}), "Could not add a side propeller");
        AircraftStructure split(&design);
        const auto aero = split.aeroModel();
        require(aero.engines.size() == 2 && std::abs(aero.engines[0].rating - 80000.0f / stockEnginePower) < 1e-5f &&
                    aero.engines[0].rating == aero.engines[1].rating, "Two propellers did not share the engine power equally");
        const auto engineIndex = static_cast<std::size_t>(std::ranges::find(layout.modules, ModuleKind::engine, &ModuleMount::kind) - layout.modules.begin());
        const auto engineCenter = split.moduleCenter(engineIndex);
        require(split.cutSphere(std::vector<glm::vec3>(split.partCount(), engineCenter + glm::vec3{0, 0, -0.6f}), 0.25f) > 0 &&
                    split.moduleHealth(engineIndex) < 1.0f && split.enginePower() < 160000.0f && !split.fatalDamage(),
                "Engine damage did not reduce its power");

        // Any hit on the pilot ends the flight but leaves the airframe in one piece.
        AircraftStructure wounded(&design);
        const auto pilotCenter = wounded.moduleCenter(*layout.pilot());
        require(wounded.cutSphere(std::vector<glm::vec3>(wounded.partCount(), pilotCenter + glm::vec3{0, 0.35f, 0}), 0.1f) > 0 &&
                    wounded.fatalDamage() && wounded.separate().empty(), "A hit on the pilot did not end the flight");
        Aircraft aircraft;
        wounded.updateAircraft(aircraft);
        require(aircraft.crashed && aircraft.enginePower == 0, "A dead pilot still flew the airplane");

        // Modules survive a save and load; an earlier engine block becomes frame.
        const auto path = std::filesystem::temp_directory_path() /
            ("mine-flight-modules-" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
        design.save(path);
        const auto loaded = AircraftBlueprint::load(path);
        std::filesystem::remove(path);
        require(loaded.snapshot() == design.snapshot(), "Saving and loading changed the modules");
    }

    void enginePrefabs()
    {
        const glm::ivec3 corner{75, 25, 65};
        for (const auto name : {"FLAT 4", "INLINE 6", "RADIAL 9", "V12"})
        {
            const ModuleMount upright{model(name), corner};
            const auto size = upright.size();
            std::size_t occupied = 0;
            upright.forEachVoxel([&](glm::ivec3, std::uint8_t) { ++occupied; });
            require(occupied > 0 && occupied < static_cast<std::size_t>(size.x * size.y * size.z),
                    "An engine prefab has no shape");
            for (std::uint8_t orientation = 0; orientation < 3; ++orientation)
            {
                auto design = AircraftBlueprint::blank();
                const ModuleMount mount{upright.model, corner, orientation};
                require(design.addModule(mount) && design.count() == occupied, "Turning the engine changed its volume");
                const AircraftStructure structure(&design);
                const auto boxMass = size.x * size.y * size.z * voxelInfo(encodeVoxel(BlockType::engine, 11)).mass;
                require(std::abs(structure.mass() - boxMass) < 0.01f,
                        "The shaped engine lost its rated mass");
                require(structure.moduleHealth(0) == 1 && structure.enginePower() == mount.info().value &&
                        analyzeAircraft(design).looseVoxels == 0, "A prefab engine starts damaged or detached");
            }
        }

        const auto path = std::filesystem::temp_directory_path() /
            ("mine-flight-engine-shapes-" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
        {
            std::ofstream file(path);
            file << "MINEFLIGHT-AIRCRAFT 7\ncontrols 0\npropellers 1\n"
                    "propeller 75 25 65 0 0 -1 0 0 -1 1 0 0 0\nwheels 0\nloadout 0 -1 -1\n"
                    "modules 1\nmodule RADIAL 9| 75 25 65 0\nvoxels 0\n";
        }
        const auto old = AircraftBlueprint::load(path);
        require(old.voxel(corner) && old.layout().propellers[0].cell == corner && old.count() == 600,
                "Loading a solid engine lost its original cells or propeller");
        old.save(path);
        require(AircraftBlueprint::load(path).snapshot() == old.snapshot(), "Resaving changed a solid engine");

        auto design = AircraftBlueprint::blank();
        const ModuleMount radial{model("RADIAL 9"), corner};
        const auto frame = encodeVoxel(BlockType::frame, 1);
        require(design.setVoxel(corner, frame) && design.addModule(radial) && !design.moduleAt(corner),
                "A corner in the open space around the radial did not accept structure");
        design.save(path);
        auto loaded = AircraftBlueprint::load(path);
        std::filesystem::remove(path);
        require(loaded.snapshot() == design.snapshot() && loaded.removeModule(0) && loaded.count() == 1 &&
                loaded.voxel(corner) == frame, "Saving or removing the radial changed the surrounding structure");
    }

    void ammunitionAndFire()
    {
        auto design = trainer();
        // A second tank behind the ammunition box.
        module(design, "TANK S", design.cellAt({-0.15f, -0.15f, 1.65f}));
        design.setLoadout({AircraftAmmo::standard, 600, 40});
        Terrain terrain(42617u);
        entt::registry entities;
        PhysicsWorld physics(entities);
        AircraftInstance target(entities, physics, terrain, nullptr, true, false, &design);
        physics.resetBody(target.entity(), {{0, 1000, 0}}, {0, 0, -50}, {});
        auto& state = target.state();
        const auto& structure = target.structure();
        const auto box = *structure.moduleOfKind(ModuleKind::ammo, 0);
        const auto center = structure.moduleCenter(box);
        const auto hit = [&] {
            const auto body = physics.bodyState(target.entity());
            const auto start = body.transform.position + body.transform.rotation * (center + glm::vec3{0, -2, 0});
            const auto end = body.transform.position + body.transform.rotation * center;
            const auto contact = target.traceProjectile(start, end, body, body);
            require(contact.has_value(), "The shot missed the ammunition box");
            target.projectileImpact(glm::mix(start, end, contact->fraction), contact->normal,
                                    body.linearVelocity + 800.0f * glm::normalize(end - start), 0.01f, 0.18f);
        };

        // An empty box only takes the bullet.
        target.setStoredRounds(0);
        auto before = structure.count();
        hit();
        require(state.detonatedBoxes == 0 && target.takeLostRounds() == 0 && before - structure.count() < 40,
                "An empty ammunition box blew up");

        // A full one blows a hole that grows with its rounds and lights the tanks it reaches.
        target.setStoredRounds(600);
        require(target.boxRounds(box) == 600, "The box did not hold the rounds aboard");
        before = structure.count();
        hit();
        const auto removed = before - structure.count();
        std::cout << "600-round blast: radius " << AircraftInstance::blastRadius(600) << " m, " << removed << " voxels\n";
        require(state.detonatedBoxes == 1 && target.takeLostRounds() == 600 && target.roundsAboard() == 0 && removed > 200,
                "A full ammunition box did not blow up and lose its rounds");
        require(AircraftInstance::blastRadius(1200) > AircraftInstance::blastRadius(300) && AircraftInstance::blastRadius(0) == 0,
                "The blast did not grow with the rounds");
        const auto explosions = target.takeExplosions();
        require(explosions.size() == 1 && std::abs(explosions[0].closingSpeed - AircraftInstance::blastRadius(600)) < 1e-5f &&
                    target.takeExplosions().empty(), "The blast was not reported once with its radius");
        require(AircraftInstance::detonationChance(600, 600) == 1.0f && AircraftInstance::detonationChance(150, 600) == 0.25f &&
                    AircraftInstance::detonationChance(0, 600) == 0.0f, "The detonation chance did not follow how full the box is");
        require(state.burningTanks == 3 && state.leakingTanks == 3, "The blast did not set both tanks on fire");

        // Fire keeps eating the structure until the fuel runs out.
        before = structure.count();
        for (int step = 0; step < 240; ++step) target.stepMovement(PhysicsWorld::fixedStep);
        require(structure.count() < before && state.burningTanks != 0, "The fire did not burn the structure around the tanks");
        state.fuelLiters = 0.0;
        target.stepMovement(PhysicsWorld::fixedStep);
        require(state.burningTanks == 0, "The fire kept burning without fuel");
        target.reset();
        require(state.burningTanks == 0 && state.detonatedBoxes == 0 && target.roundsAboard() == 600,
                "Restart did not put out the fire and restore the rounds");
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
        pylonsAndLoadout();
        loadoutCapacityAndFuel();
        analysis();
        flight();
        twinEngines();
        mountedRotations();
        modules();
        enginePrefabs();
        ammunitionAndFire();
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
