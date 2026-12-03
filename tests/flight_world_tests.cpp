#include <cstdlib>
#include <algorithm>
#include <chrono>
#include <exception>
#include <filesystem>
#include <iostream>
#include <fstream>
#include <map>
#include <sstream>
#include <stdexcept>
#include <thread>

#include "platform/window.h"
#include "rendering/renderer.h"
#include "rendering/mesh.h"
#include "rendering/render_system.h"
#include "scene/environment.h"
#include "flight/aircraft_analysis.h"
#include "flight/aircraft_blueprint.h"
#include "flight/aircraft_structure.h"
#include "flight/airplane_mesh.h"
#include "flight/flight_world.h"
#include "flight/flight_camera.h"
#include "flight/flight_controls.h"
#include "scenes/aircraft_editor_scene.h"
#include "scenes/flight_scene.h"
#include "scenes/main_menu_scene.h"
#include "scenes/scene_ids.h"
#include "scene/scene_manager.h"
#include "terrain/airfield.h"
#include "ui/ui_canvas.h"

namespace
{
    void require(bool value, const char* message)
    {
        if (!value) throw std::runtime_error(message);
    }

    void exerciseBombs(Renderer& renderer)
    {
        entt::registry entities;
        FlightWorld world(entities);
        auto& aircraft = world.aircraft();
        world.physics().resetBody(aircraft.entity(), {{Airfield::centerX, Airfield::elevation + 28.0f, Airfield::startZ}},
                                  {0, 0, -60}, {0, 0, 0});
        require(world.bombsAboard() == 6 && world.selectedBomb() == BombType::light, "Stock loadout did not arm all six pylons");
        world.cycleBomb();
        world.cycleBomb();
        require(world.selectedBomb() == BombType::heavy, "Bomb selection skipped the heavy preset");
        const auto aim = world.predictBombImpact();
        require(aim && std::abs(aim->point.y - Airfield::elevation) < 0.01f, "Bomb predictor missed the runway");
        const auto eye = aim->point + glm::vec3{0, 30, 15};
        PerspectiveCamera camera(glm::radians(64.0f), 1.0f, 12000.0f);
        camera.lookAt(eye, aim->point);
        const RenderView view{320, 240, camera.projection(320.0f / 240.0f), camera.view(), eye};
        RenderQueue ground;
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(3);
        const auto coversImpact = [&](const RenderItem& item) {
            return item.bounds && item.bounds->minimum.x <= aim->point.x && item.bounds->maximum.x >= aim->point.x &&
                   item.bounds->minimum.z <= aim->point.z && item.bounds->maximum.z >= aim->point.z;
        };
        do
        {
            ground.clear();
            world.streamTerrain(eye);
            world.submitTerrain(ground, false);
            if (std::ranges::any_of(ground, coversImpact)) break;
            std::this_thread::sleep_for(std::chrono::milliseconds(2));
        } while (std::chrono::steady_clock::now() < deadline);
        require(std::ranges::any_of(ground, coversImpact), "Impact terrain did not stream in time to render the marker");
        const auto sampleGround = [&] {
            renderer.renderScene(ground, {}, {}, view);
            std::array<unsigned char, 4> pixel{};
            glReadPixels(160, 120, 1, 1, GL_RGBA, GL_UNSIGNED_BYTE, pixel.data());
            return pixel;
        };
        const auto unmarked = sampleGround();
        world.setGroundMarker(aim->point);
        const auto marked = sampleGround();
        require(marked[0] > unmarked[0] + 30 && marked[0] > marked[2] + 60, "The ground marker did not appear at the predicted point");
        UiCanvas canvas;
        FlightWeaponHud().buildBombs(canvas, view, world, &*aim);
        require(!canvas.vertices().empty(), "The bomb HUD did not render its prediction");

        std::optional<glm::vec3> blast;
        world.setSoundSink([&](const WorldSoundEvent& event) {
            if (event.kind == WorldSound::explosion) blast = event.position;
        });
        require(world.releaseBomb() && world.bombsAboard() == 5, "Bomb release did not consume one store");
        for (int step = 0; step < 180 && !blast; ++step) world.update(1.0f / 60.0f);
        require(blast && glm::distance(*blast, aim->point) < 0.001f, "Released bomb missed the prediction");
        require(world.terrain().heightAt(aim->point.x, aim->point.z) < Airfield::elevation - 4.0f,
                "Bomb impact did not excavate the runway");
        world.resetAircraft();
        require(world.bombsAboard() == 6 && world.selectedBomb() == BombType::light, "Restart did not restore the bomb loadout");
    }

    void exerciseEngineSmoke()
    {
        entt::registry entities;
        FlightWorld world(entities, WorldMode::client);
        auto& player = world.aircraft();
        auto& peer = world.addPeerAircraft(1, 1, false);
        player.setVisible(true);
        peer.setVisible(true);
        const auto cloudStats = [&](bool remote) {
            struct Stats { int count = 0; float darkest = 1; } stats;
            for (const auto entity : entities.view<const ParticleEmitter>())
                for (const auto& puff : entities.get<const ParticleEmitter>(entity).system->particles())
                    if (puff.shape == ParticleShape::Cloud && (puff.position.x > 50) == remote)
                    {
                        ++stats.count;
                        stats.darkest = std::min(stats.darkest, puff.color.r);
                    }
            return stats;
        };
        const auto fly = [&](float z) {
            constexpr float seconds = 1.0f / 60;
            for (int frame = 0; frame < 30; ++frame)
            {
                player.setReplicaPose({{{0, 1500, z - frame}}, {0, 0, -60}, {0, 0, 0}});
                peer.setReplicaPose({{{100, 1500, z - frame}}, {0, 0, -60}, {0, 0, 0}});
                world.update(seconds);
            }
        };
        player.state().integrity.engine = 0.60f;
        fly(0);
        require(cloudStats(false).count == 0 && cloudStats(true).count == 0, "Healthy engines emitted smoke");

        player.state().integrity.engine = 0.45f;
        peer.state().integrity.engine = 0;
        fly(-30);
        const auto light = cloudStats(false);
        const auto heavy = cloudStats(true);
        require(light.count > 0 && heavy.count > light.count && heavy.darkest < light.darkest,
                "Engine smoke did not become denser and darker with damage");

        const auto fuelDrops = [&] {
            int count = 0;
            for (const auto entity : entities.view<const ParticleEmitter>())
                for (const auto& drop : entities.get<const ParticleEmitter>(entity).system->particles())
                    if (drop.shape == ParticleShape::Disc && drop.color.b > drop.color.r && drop.position.x < 50)
                        ++count;
            return count;
        };
        player.state().leakingTanks = 1;
        fly(-60);
        require(fuelDrops() > 0, "A leaking tank did not emit fuel droplets");
        player.state().fuelLiters = 0;
        world.update(1.1f);
        require(fuelDrops() == 0, "An empty tank kept emitting fuel droplets");

        player.resetReplica();
        require(cloudStats(false).count == 0, "Aircraft reset kept its engine smoke");
        peer.state().obliterated = true;
        world.update(3.0f);
        require(cloudStats(true).count == 0, "Destroyed aircraft kept emitting engine smoke");
    }

    struct TemporaryBlueprint
    {
        std::filesystem::path path = std::filesystem::temp_directory_path() /
            ("mine-flight-workshop-" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
        ~TemporaryBlueprint()
        {
            std::error_code error;
            std::filesystem::remove(path, error);
        }
    };

    void exerciseAircraftWorkshop(Window& window, Renderer& renderer)
    {
        auto blueprint = std::make_shared<AircraftBlueprint>();
        require(analyzeAircraft(*blueprint).flightReady, "Stock blueprint cannot test fly");
        const auto stockCount = blueprint->count();

        SceneManager scenes;
        scenes.registerScene(std::string(aircraftEditorSceneId), [blueprint] {
            return std::make_unique<AircraftEditorScene>(blueprint);
        });
        scenes.registerScene(std::string(aircraftTestFlightSceneId), [blueprint] {
            return std::make_unique<FlightScene>(WorldMode::offline, "", flightDefaultPort, false, blueprint.get());
        });
        scenes.requestScene(aircraftEditorSceneId);
        require(scenes.applyPendingChange(), "Aircraft workshop scene did not open");
        renderer.renderScene(*scenes.active(), 800, 600);
        require(glGetError() == GL_NO_ERROR, "Aircraft workshop did not render");

        const auto handle = glfwGetCurrentContext();
        const auto cursor = glfwSetCursorPosCallback(handle, nullptr);
        const auto button = glfwSetMouseButtonCallback(handle, nullptr);
        const auto key = glfwSetKeyCallback(handle, nullptr);
        const auto scroll = glfwSetScrollCallback(handle, nullptr);
        require(cursor && button && key && scroll, "Window is missing workshop input callbacks");
        glfwSetCursorPosCallback(handle, cursor);
        glfwSetMouseButtonCallback(handle, button);
        glfwSetKeyCallback(handle, key);
        glfwSetScrollCallback(handle, scroll);
        constexpr int viewWidth = 800;
        constexpr int viewHeight = 600;
        const auto frame = [&] {
            window.pollEvents();
            scenes.active()->update({window.input(), 1.0f / 60, 0, false, viewWidth, viewHeight, scenes});
        };
        const auto tap = [&](int code, int modifiers = 0) {
            key(handle, code, 0, GLFW_PRESS, modifiers);
            frame();
            key(handle, code, 0, GLFW_RELEASE, modifiers);
            frame();
        };
        const auto chord = [&](int held, int code) {
            key(handle, held, 0, GLFW_PRESS, 0);
            tap(code);
            key(handle, held, 0, GLFW_RELEASE, 0);
            frame();
        };
        const auto workshopQueue = [&] {
            RenderQueue queue;
            for (const auto& submit : scenes.active()->renderSources()) submit(queue);
            return queue;
        };
        const auto workshopItems = [&] { return workshopQueue().size(); };
        const auto click = [&](glm::vec2 where, int code) {
            cursor(handle, where.x, where.y);
            frame();
            button(handle, code, GLFW_PRESS, 0);
            frame();
            button(handle, code, GLFW_RELEASE, 0);
            frame();
        };
        // The workshop lays out a 1100 x 700 design scaled to fit; at 800 x 600 one unit is 8/11 pixel.
        const auto ui = [](float x, float y) { return glm::vec2{x, y} * (800.0f / 1100.0f); };
        auto* editor = dynamic_cast<AircraftEditorScene*>(scenes.active());
        require(editor, "The workshop scene has the wrong type");

        auto& camera = scenes.active()->camera();
        const auto initialEye = camera.position();
        require(workshopItems() >= 5, "Workshop did not start with 3D aircraft geometry");
        const auto axisTip = glm::vec2{220 + 57, 52 + 62} + glm::vec2(glm::mat3(camera.view()) * glm::vec3{1, 0, 0}) * glm::vec2{31, -31};
        click(ui(axisTip.x, axisTip.y), GLFW_MOUSE_BUTTON_LEFT);
        require(glm::normalize(camera.position() - glm::vec3{0, 0, -0.3f}).x > 0.999f, "The XYZ view guide did not snap to the X axis");
        tap(GLFW_KEY_HOME);
        cursor(handle, 400, 290);
        frame();
        button(handle, GLFW_MOUSE_BUTTON_MIDDLE, GLFW_PRESS, 0);
        frame();
        cursor(handle, 450, 310);
        frame();
        button(handle, GLFW_MOUSE_BUTTON_MIDDLE, GLFW_RELEASE, 0);
        frame();
        require(glm::distance(camera.position(), initialEye) > 0.5f, "Dragging did not orbit the workshop camera");
        scroll(handle, 0, 2);
        frame();
        require(glm::distance(camera.position(), glm::vec3{0, 0, -0.3f}) < glm::distance(initialEye, glm::vec3{0, 0, -0.3f}),
                "Scrolling did not zoom in");
        tap(GLFW_KEY_HOME);
        require(glm::distance(camera.position(), initialEye) < 0.001f, "Home did not frame the aircraft");

        const auto project = [&](glm::vec3 point) {
            const auto& activeCamera = scenes.active()->camera();
            const auto projected = activeCamera.projection(800.0f / 600) * activeCamera.view() * glm::vec4{point, 1};
            const auto ndc = glm::vec2(projected) / projected.w;
            return glm::vec2{(ndc.x + 1) * 400, (1 - ndc.y) * 300};
        };

        // A visible outward face of the right wing, inside the 3D viewport.
        const glm::ivec3 outward{1, 0, 0};
        std::optional<glm::ivec3> anchor;
        glm::vec2 pixel{0};
        blueprint->forEachVoxel([&](glm::ivec3 cell, std::uint8_t voxel, std::uint8_t group) {
            if (anchor || group || voxelBlock(voxel) != BlockType::wing || blueprint->voxel(cell + outward)) return;
            const auto face = blueprint->center(cell) + glm::vec3(outward) * (AircraftBlueprint::cellSize * 0.5f);
            if (face.x < 3.0f) return;
            const auto ray = glm::normalize(face - initialEye);
            const auto hit = blueprint->trace(initialEye, face + ray);
            const auto at = project(face);
            if (hit && hit->cell == cell && hit->normal.x == 1 && at.x > 170 && at.x < 590 && at.y > 50 && at.y < 520)
            {
                anchor = cell;
                pixel = at;
            }
        });
        require(anchor.has_value(), "No visible wingtip face found");
        const auto cell = *anchor + outward;
        const auto mirrorCell = blueprint->cellAt(blueprint->center(cell) * glm::vec3{-1, 1, 1});
        const auto press = [&](std::string_view label, std::size_t nth = 0) {
            const auto center = editor->buttonCenter(label, nth);
            require(center.has_value(), "A workshop button is missing or disabled");
            click(ui(center->x, center->y), GLFW_MOUSE_BUTTON_LEFT);
        };

        // Parts: a propeller previewed on hover, then mounted on the clicked face.
        press("PARTS");
        require(editor->mode() == AircraftEditorScene::Mode::parts, "The Parts tab did not open");
        cursor(handle, 20, 300);
        frame();
        tap(GLFW_KEY_N);
        const auto beforePreview = workshopItems();
        const auto installedPropellers = blueprint->layout().propellers.size();
        cursor(handle, pixel.x, pixel.y);
        frame();
        const auto preview = workshopQueue();
        require(preview.size() == beforePreview + 1 && blueprint->layout().propellers.size() == installedPropellers,
                "Hovering a mount face did not preview the propeller before installation");
        renderer.renderScene(*scenes.active(), 800, 600);
        require(glGetError() == GL_NO_ERROR, "The workshop propeller preview did not render");
        click(pixel, GLFW_MOUSE_BUTTON_LEFT);
        const auto& mounts = blueprint->layout().propellers;
        require(mounts.size() == installedPropellers + 1 && mounts.back().cell == *anchor &&
                mounts.back().normal == glm::vec3(outward) && editor->selectedPropeller() == installedPropellers &&
                std::ranges::any_of(workshopQueue(), [&](const auto& item) {
                    return &item.mesh == &preview.back().mesh && item.model == preview.back().model;
                }), "The installed propeller did not match the workshop preview");

        const auto dragRing = [&](glm::vec3 pivot, int chosenAxis, bool cancel = false) {
            const auto& viewCamera = scenes.active()->camera();
            const auto projection = viewCamera.projection(800.0f / 600.0f);
            const auto clip = projection * viewCamera.view() * glm::vec4{pivot, 1};
            const float radius = 2.0f * 66.0f * (800.0f / 1100.0f) * clip.w / (600.0f * projection[1][1]);
            std::array<std::array<glm::vec2, 64>, 3> rings;
            for (int axis = 0; axis < 3; ++axis)
                for (int i = 0; i < 64; ++i)
                {
                    const float angle = glm::two_pi<float>() * i / 64;
                    glm::vec3 offset{0};
                    offset[(axis + 1) % 3] = radius * std::cos(angle);
                    offset[(axis + 2) % 3] = radius * std::sin(angle);
                    rings[axis][i] = project(pivot + offset);
                }
            glm::vec2 handlePoint{0}, dragTo{0};
            float best = 0;
            const auto& ring = rings[chosenAxis];
            for (int i = 0; i < 64; ++i)
            {
                const auto point = ring[i];
                if (point.x < 165 || point.x > 600 || point.y < 48 || point.y > 520) continue;
                float distance = 100;
                for (const int axis : {(chosenAxis + 1) % 3, (chosenAxis + 2) % 3})
                    for (const auto other : rings[axis]) distance = std::min(distance, glm::distance(other, point));
                const auto tangent = ring[(i + 1) % 64] - ring[(i + 63) % 64];
                if (distance <= best || glm::length(tangent) < 4) continue;
                best = distance;
                handlePoint = point;
                dragTo = point + glm::normalize(tangent) * 32.0f;
            }
            require(best > 10, "No visible rotation handle was found");
            cursor(handle, handlePoint.x, handlePoint.y);
            frame();
            button(handle, GLFW_MOUSE_BUTTON_LEFT, GLFW_PRESS, 0);
            frame();
            cursor(handle, dragTo.x, dragTo.y);
            frame();
            renderer.renderScene(*scenes.active(), 800, 600);
            require(glGetError() == GL_NO_ERROR, "The rotation gizmo did not render during a drag");
            if (cancel) tap(GLFW_KEY_ESCAPE);
            button(handle, GLFW_MOUSE_BUTTON_LEFT, GLFW_RELEASE, 0);
            frame();
        };
        tap(GLFW_KEY_V);
        const auto pivot = AirplaneMesh::propellerTransform(blueprint->mountPosition(mounts.back().cell), mounts.back()).position;
        const auto undoBeforeRotation = editor->undoDepth();
        dragRing(pivot, 1, true);
        require(mounts.back().rotation == neutralPartRotation && editor->undoDepth() == undoBeforeRotation,
                "Canceling a rotation changed the design or its undo history");
        key(handle, GLFW_KEY_LEFT_SHIFT, 0, GLFW_PRESS, 0);
        dragRing(pivot, 1);
        key(handle, GLFW_KEY_LEFT_SHIFT, 0, GLFW_RELEASE, 0);
        frame();
        const auto rotated = mounts.back().rotation;
        const auto steps = glm::degrees(glm::angle(rotated)) / 15.0f;
        require(std::abs(rotated.y) > 0.05f && std::abs(rotated.x) + std::abs(rotated.z) < 0.001f &&
                    std::abs(steps - std::round(steps)) < 0.001f && editor->undoDepth() == undoBeforeRotation + 1,
                "Dragging the Y ring did not snap the propeller rotation or record a single undo step");
        TemporaryBlueprint rotatedSave;
        blueprint->save(rotatedSave.path);
        require(AircraftBlueprint::load(rotatedSave.path).layout().propellers.back().rotation == rotated,
                "The rotated propeller did not round trip through the workshop save file");
        chord(GLFW_KEY_LEFT_CONTROL, GLFW_KEY_Z);
        require(mounts.back().rotation == neutralPartRotation, "Undo did not restore the propeller orientation");
        chord(GLFW_KEY_LEFT_CONTROL, GLFW_KEY_Y);
        require(mounts.back().rotation == rotated, "Redo did not restore the rotated angle");
        chord(GLFW_KEY_LEFT_CONTROL, GLFW_KEY_Z);
        chord(GLFW_KEY_LEFT_CONTROL, GLFW_KEY_Z);
        require(mounts.size() == installedPropellers, "Undo did not remove the installed propeller");

        // A fuel tank from the library: a mirrored pair beyond both wingtips.
        const auto tanks = blueprint->layout().moduleCount(ModuleKind::fuel);
        const auto fuel = blueprint->loadoutCapacity().fuelLiters;
        press("TANK S");
        require(editor->tool() == AircraftEditorScene::Tool::module, "A library card did not arm module placement");
        cursor(handle, 20, 300);
        frame();
        const auto withoutGhost = workshopItems();
        cursor(handle, pixel.x, pixel.y);
        frame();
        require(workshopItems() == withoutGhost + 2, "Hovering did not preview the module and its mirrored twin");
        click(pixel, GLFW_MOUSE_BUTTON_LEFT);
        require(blueprint->layout().moduleCount(ModuleKind::fuel) == tanks + 2 && blueprint->loadoutCapacity().fuelLiters == fuel + 80 &&
                    blueprint->moduleAt(cell).has_value(), "Placing a mirrored tank pair did not add both tanks");
        tap(GLFW_KEY_ESCAPE);
        click(project(blueprint->center(cell)), GLFW_MOUSE_BUTTON_LEFT);
        require(editor->selectedModule().has_value(), "Clicking a placed tank did not select it");
        tap(GLFW_KEY_DELETE);
        require(blueprint->layout().moduleCount(ModuleKind::fuel) == tanks + 1, "Delete did not remove the selected tank");
        chord(GLFW_KEY_LEFT_CONTROL, GLFW_KEY_Z);
        chord(GLFW_KEY_LEFT_CONTROL, GLFW_KEY_Z);
        require(blueprint->layout().moduleCount(ModuleKind::fuel) == tanks && !blueprint->voxel(cell),
                "Undo did not take the tanks back out");

        // Controls: select a surface with the pointer and tilt it.
        press("CONTROLS");
        tap(GLFW_KEY_V);
        std::optional<glm::vec2> rudderPixel;
        blueprint->forEachVoxel([&](glm::ivec3 voxel, std::uint8_t, std::uint8_t group) {
            if (group != 4 || rudderPixel) return;
            const auto center = blueprint->center(voxel);
            const auto hit = blueprint->trace(initialEye, center);
            const auto at = project(center);
            if (hit && hit->cell == voxel && at.x > 170 && at.x < 580 && at.y > 80 && at.y < 520) rudderPixel = at;
        });
        require(rudderPixel.has_value(), "No visible rudder voxel was found");
        click(*rudderPixel, GLFW_MOUSE_BUTTON_LEFT);
        require(editor->selectedControl() == 3, "The pointer did not select the clicked control surface");
        dragRing(AircraftStructure(blueprint.get()).pivots()[4], 0);
        require(std::abs(blueprint->layout().controls[3].rotation.x) > 0.05f, "The X ring did not rotate the selected control surface");
        chord(GLFW_KEY_LEFT_CONTROL, GLFW_KEY_Z);

        // Structure: mirrored placement and erasing.
        press("STRUCTURE");
        require(editor->mode() == AircraftEditorScene::Mode::structure && editor->tool() == AircraftEditorScene::Tool::place,
                "The Structure tab did not open with the place tool");
        cursor(handle, 20, 300);
        frame();
        const auto unselectedItems = workshopItems();
        cursor(handle, pixel.x, pixel.y);
        frame();
        require(workshopItems() == unselectedItems + 2, "Hover did not preview both mirrored placement cells");
        renderer.renderScene(*scenes.active(), 800, 600);
        require(glGetError() == GL_NO_ERROR, "3D workshop preview did not render");
        click(pixel, GLFW_MOUSE_BUTTON_LEFT);
        require(blueprint->count() == stockCount + 2 && blueprint->voxel(cell) && blueprint->voxel(mirrorCell),
                "3D face placement did not add both mirrored voxels");
        require(voxelBlock(blueprint->voxel(cell)) == BlockType::frame, "Placement ignored the selected block type");
        click(project(blueprint->center(cell)), GLFW_MOUSE_BUTTON_RIGHT);
        require(blueprint->count() == stockCount && !blueprint->voxel(cell) && !blueprint->voxel(mirrorCell),
                "3D erase did not remove both mirrored voxels");
        chord(GLFW_KEY_LEFT_CONTROL, GLFW_KEY_Z);
        require(blueprint->count() == stockCount + 2, "Undo did not restore the erased voxels");
        chord(GLFW_KEY_LEFT_CONTROL, GLFW_KEY_Y);
        require(blueprint->count() == stockCount, "Redo did not erase them again");

        // A 3 brush stamps a block of cells.
        press("3");
        cursor(handle, pixel.x, pixel.y);
        frame();
        require(workshopItems() > unselectedItems + 10, "A larger brush did not preview a larger stamp");
        press("1");

        tap(GLFW_KEY_M);
        tap(GLFW_KEY_2);
        click(pixel, GLFW_MOUSE_BUTTON_LEFT);
        require(blueprint->count() == stockCount + 1 && voxelBlock(blueprint->voxel(cell)) == BlockType::wing &&
                !blueprint->voxel(mirrorCell), "Placement with mirroring off did not add a single wing voxel");
        tap(GLFW_KEY_M);

        // Shift-paint retypes a voxel without moving it.
        tap(GLFW_KEY_C);
        tap(GLFW_KEY_4);
        key(handle, GLFW_KEY_LEFT_SHIFT, 0, GLFW_PRESS, 0);
        click(project(blueprint->center(cell)), GLFW_MOUSE_BUTTON_LEFT);
        key(handle, GLFW_KEY_LEFT_SHIFT, 0, GLFW_RELEASE, 0);
        frame();
        require(voxelBlock(blueprint->voxel(cell)) == BlockType::ballast && blueprint->count() == stockCount + 1,
                "Shift paint did not change the block type in place");

        // A one-cell selection moves with the arrows and Ctrl copies it.
        tap(GLFW_KEY_S);
        click(project(blueprint->center(cell)), GLFW_MOUSE_BUTTON_LEFT);
        click(project(blueprint->center(cell)), GLFW_MOUSE_BUTTON_LEFT);
        tap(GLFW_KEY_RIGHT);
        const auto moved = cell + glm::ivec3{1, 0, 0};
        require(!blueprint->voxel(cell) && voxelBlock(blueprint->voxel(moved)) == BlockType::ballast,
                "The arrow key did not move the selected voxel");
        chord(GLFW_KEY_LEFT_CONTROL, GLFW_KEY_LEFT);
        require(voxelBlock(blueprint->voxel(cell)) == BlockType::ballast && voxelBlock(blueprint->voxel(moved)) == BlockType::ballast,
                "Ctrl and an arrow did not copy the selection");
        chord(GLFW_KEY_LEFT_CONTROL, GLFW_KEY_Z);
        chord(GLFW_KEY_LEFT_CONTROL, GLFW_KEY_Z);
        require(voxelBlock(blueprint->voxel(cell)) == BlockType::ballast && !blueprint->voxel(moved),
                "Undo did not put the selection back");
        press("DESELECT");

        // The section cut hides the far side; picking ignores hidden cells.
        press("CUT X");
        renderer.renderScene(*scenes.active(), 800, 600);
        require(glGetError() == GL_NO_ERROR, "The section cut did not render");
        press("NO CUT");

        const auto& report = editor->report();
        require(report.mass > 900 && report.wingArea > 5 && report.neutralPoint && report.staticThrust > 1000 &&
                report.enginePower == 225000.0f && report.controls.size() == 4 && report.authority.y > 1,
                "The design report is missing flight figures");
        const auto uiVertices = [&] {
            UiCanvas canvas;
            const RenderView view{800, 600, camera.projection(800.0f / 600), camera.view(), camera.position()};
            scenes.active()->uiLayers().front()(canvas, view);
            return canvas.vertices().size();
        };
        const auto withOverlay = uiVertices();
        tap(GLFW_KEY_O);
        require(uiVertices() < withOverlay, "The overlay did not draw the CG, lift and thrust markers");
        tap(GLFW_KEY_O);

        // Control groups: a new mirrored pair, then assignment by drag.
        press("CONTROLS");
        tap(GLFW_KEY_G);
        const auto groups = blueprint->layout().controls.size();
        press("+ L/R PAIR");
        require(blueprint->layout().controls.size() == groups + 2 && blueprint->layout().controls[groups].axes[1] &&
                editor->selectedControl() == groups, "+ L/R PAIR did not add a selected roll pair");
        click(project(blueprint->center(cell)), GLFW_MOUSE_BUTTON_LEFT);
        require(blueprint->group(cell) == groups + 1, "Control assignment did not move the voxel into the group");
        click(project(blueprint->center(cell)), GLFW_MOUSE_BUTTON_RIGHT);
        require(blueprint->group(cell) == 0, "Right click did not return the voxel to the airframe");
        tap(GLFW_KEY_DELETE);
        require(blueprint->layout().controls.size() == groups + 1, "Delete did not remove the selected group");

        press("LOADOUT");
        require(editor->mode() == AircraftEditorScene::Mode::loadout, "The Loadout tab did not open");
        press("HEAVY");
        press("0");
        press("+100");
        press("+1");
        press("0", 1);
        press("+10");
        const AircraftLoadout expectedLoadout{AircraftAmmo::heavy, 101, 10};
        require(blueprint->layout().loadout == expectedLoadout, "The workshop did not apply the chosen ammo and fuel");
        chord(GLFW_KEY_LEFT_CONTROL, GLFW_KEY_Z);
        require(blueprint->layout().loadout.fuelLiters == 0, "Undo did not restore the previous fuel setting");
        chord(GLFW_KEY_LEFT_CONTROL, GLFW_KEY_Y);
        require(blueprint->layout().loadout == expectedLoadout, "Redo did not restore the loadout");
        press("HEAVY", 1);
        require(blueprint->layout().pylons.front().bomb == BombType::heavy, "The workshop did not arm the selected pylon");
        chord(GLFW_KEY_LEFT_CONTROL, GLFW_KEY_Z);
        require(blueprint->layout().pylons.front().bomb == BombType::light, "Undo did not restore the pylon's previous bomb");
        renderer.renderScene(*scenes.active(), 800, 600);
        require(glGetError() == GL_NO_ERROR, "The Loadout tab did not render");

        TemporaryBlueprint save;
        blueprint->save(save.path);
        auto loaded = AircraftBlueprint::load(save.path);
        require(loaded.snapshot() == blueprint->snapshot(), "Saving and loading changed the design");

        // Earlier files had a seat, engine mounts with a kind, and no modules or rotations.
        const auto writeLegacyComponents = [&](const TemporaryBlueprint& file, bool loadout) {
            std::ifstream current(save.path);
            std::ofstream earlier(file.path);
            std::string line;
            std::getline(current, line);
            earlier << "MINEFLIGHT-AIRCRAFT " << (loadout ? 5 : 4) << "\nseat 0\n";
            bool skipModules = false;
            while (std::getline(current, line))
            {
                if (!loadout && line.starts_with("loadout ")) continue;
                if (line.starts_with("pylons ") || line.starts_with("pylon ")) continue;
                if (line.starts_with("modules ")) { skipModules = true; continue; }
                if (skipModules && line.starts_with("module ")) continue;
                skipModules = false;
                if (line.starts_with("control "))
                {
                    std::istringstream fields(line);
                    std::string label, axes;
                    bool inverted, hinge;
                    float degrees;
                    fields >> label >> axes >> inverted >> degrees >> hinge;
                    earlier << label << ' ' << axes << ' ' << inverted << ' ' << degrees << ' ' << hinge;
                    std::string item;
                    if (hinge)
                        for (int i = 0; i < 6; ++i) { fields >> item; earlier << ' ' << item; }
                    for (int i = 0; i < 4; ++i) fields >> item;
                    std::getline(fields, line);
                }
                else if (line.starts_with("propellers ")) line = "engines " + line.substr(11);
                else if (line.starts_with("propeller "))
                {
                    for (int i = 0; i < 4; ++i) line.resize(line.rfind(' '));
                    line = "engine " + line.substr(10) + " 1";
                }
                else if (line.starts_with("wheel "))
                    for (int i = 0; i < 4; ++i) line.resize(line.rfind(' '));
                earlier << line << '\n';
            }
        };
        std::size_t structureVoxels = 0;
        blueprint->forEachVoxel([&](glm::ivec3, std::uint8_t voxel, std::uint8_t) { structureVoxels += !moduleVoxel(voxel); });
        TemporaryBlueprint versionFour;
        writeLegacyComponents(versionFour, false);
        const auto legacyDesign = AircraftBlueprint::load(versionFour.path);
        require(legacyDesign.layout().loadout == AircraftLoadout{} && legacyDesign.count() == structureVoxels &&
                    legacyDesign.layout().propellers.size() == blueprint->layout().propellers.size() && legacyDesign.layout().modules.empty(),
                "An earlier aircraft file did not load its structure, propellers and default loadout");
        TemporaryBlueprint versionFive;
        writeLegacyComponents(versionFive, true);
        const auto previousDesign = AircraftBlueprint::load(versionFive.path);
        require(previousDesign.layout().loadout == blueprint->layout().loadout &&
                    previousDesign.layout().propellers.front().rotation == neutralPartRotation &&
                    previousDesign.layout().wheels.front().rotation == neutralPartRotation &&
                    previousDesign.layout().controls.front().rotation == neutralPartRotation,
                "An earlier loaded design lost its loadout or neutral component orientations");

        TemporaryBlueprint legacy;
        {
            std::ofstream file(legacy.path, std::ios::binary);
            file << "MINEFLIGHT-WINGS 1\n";
            const auto stock = AirplaneMesh::voxelParts();
            for (std::size_t side = 1; side <= 2; ++side)
            {
                const auto& part = stock[side];
                const glm::ivec3 padding{10, 2, 10};
                const auto extent = part.size() + padding * 2;
                for (int z = 0; z < extent.z; ++z)
                    for (int y = 0; y < extent.y; ++y)
                    {
                        for (int x = 0; x < extent.x; ++x)
                            file.put(static_cast<char>('0' + part.get(glm::ivec3{x, y, z} - padding)));
                        file.put('\n');
                    }
            }
        }
        const auto migrated = AircraftBlueprint::load(legacy.path);
        require(migrated.layout().controls.size() == 4 && migrated.layout().propellers.size() == 1 &&
                analyzeAircraft(migrated).flightReady, "Wing-only blueprint did not migrate into a full aircraft");

        key(handle, GLFW_KEY_ENTER, 0, GLFW_PRESS, 0);
        frame();
        require(scenes.applyPendingChange() && scenes.activeName() == aircraftTestFlightSceneId,
                "Test Fly did not launch the edited aircraft");
        key(handle, GLFW_KEY_ENTER, 0, GLFW_RELEASE, 0);
        frame();
        renderer.renderScene(*scenes.active(), 800, 600);
        require(glGetError() == GL_NO_ERROR, "Test Fly did not render the fueled aircraft and HUD");
        bool foundCustomAircraft = false;
        for (const auto entity : scenes.active()->registry().view<Aircraft>())
            foundCustomAircraft |= std::abs(scenes.active()->registry().get<Aircraft>(entity).currentMass - AircraftStructure().mass()) > 0.5f;
        require(foundCustomAircraft, "The ballast voxel did not change the test aircraft's mass");
        key(handle, GLFW_KEY_F6, 0, GLFW_PRESS, 0);
        frame();
        require(scenes.applyPendingChange() && scenes.activeName() == aircraftEditorSceneId && blueprint->voxel(cell),
                "Returning from test flight lost the edit");
        key(handle, GLFW_KEY_F6, 0, GLFW_RELEASE, 0);
        frame();
        editor = dynamic_cast<AircraftEditorScene*>(scenes.active());

        {
            entt::registry entities;
            FlightWorld world(entities, WorldMode::offline, false, blueprint.get());
            auto& aircraft = world.aircraft();
            require(aircraft.state().fuelLiters == 10.0 && world.weapons().definition().name == "HEAVY AMMO" &&
                    world.weapons().ammunition() == 101 && world.weapons().reserveRounds() == 0,
                    "Test Fly did not install the authored loadout");
            const auto body = world.bodyState(aircraft);
            const auto point = blueprint->center(cell);
            const auto tip = body.transform.position + body.transform.rotation * point;
            const auto before = aircraft.structure().count();
            aircraft.crash({tip, {0, 1, 0}, 18, {0, -18, 0}});
            require(aircraft.structure().count() < before && aircraft.state().integrity.wingFraction(1) < 1,
                    "An authored voxel did not participate in structural damage");
            const auto damagedMass = aircraft.structure().mass() + aircraft.state().fuelMass();
            const auto inverseMass = world.physics().massProperties(aircraft.entity()).inverseMass;
            require(std::abs(1.0f / inverseMass - damagedMass) < 0.001 &&
                    std::abs(aircraft.state().currentMass - damagedMass) < 0.001,
                    "Rebuilding the damaged collider lost the remaining fuel mass");
            world.resetAircraft();
            require(aircraft.structure().count() == before, "Reset did not restore the authored blueprint");
        }

        // New asks to confirm, then for an engine to build around.
        press("NEW");
        require(blueprint->count() > 1000 && !editor->choosingEngine(), "New erased the design before confirmation");
        press("CONFIRM NEW");
        require(blueprint->count() > 1000 && editor->choosingEngine(), "Confirming New did not offer the engines");
        press("GLIDER");
        require(blueprint->count() == 2 && !analyzeAircraft(*blueprint).flightReady && !editor->choosingEngine(),
                "A glider should start from two seed voxels and not be ready to fly");
        chord(GLFW_KEY_LEFT_CONTROL, GLFW_KEY_Z);
        require(blueprint->count() > 1000, "Undo did not bring back the design replaced by New");
        press("NEW");
        press("CONFIRM NEW");
        press("RADIAL 9");
        const auto engineVoxels = blueprint->count();
        require(blueprint->layout().modules.size() == 1 && blueprint->layout().modules[0].kind() == ModuleKind::engine &&
                    engineVoxels > 0 && engineVoxels < 600 && editor->mode() == AircraftEditorScene::Mode::structure,
                "Choosing an engine did not start the design from it");
        chord(GLFW_KEY_LEFT_CONTROL, GLFW_KEY_Z);
        chord(GLFW_KEY_LEFT_CONTROL, GLFW_KEY_Y);
        require(blueprint->count() == engineVoxels, "Redo did not return to the engine-only design");

        // A wheel on the engine, tuned and tilted from the Parts tab.
        std::optional<glm::ivec3> first;
        blueprint->forEachVoxel([&](glm::ivec3 at, std::uint8_t, std::uint8_t) {
            // Test Fly replaced the workshop scene, so ask the current one for its camera.
            const auto hit = blueprint->trace(scenes.active()->camera().position(), blueprint->center(at));
            if (!first && hit && hit->cell == at) first = at;
        });
        require(first.has_value(), "No visible engine voxel was found");
        press("PARTS");
        tap(GLFW_KEY_W);
        click(project(blueprint->center(*first)), GLFW_MOUSE_BUTTON_LEFT);
        require(blueprint->layout().wheels.size() == 1 && blueprint->layout().wheels[0].cell == *first &&
                !blueprint->layout().wheels[0].steerable, "The Wheel tool did not mount a wheel on the clicked voxel");
        tap(GLFW_KEY_S);
        tap(GLFW_KEY_RIGHT_BRACKET);
        Aircraft standardWheel;
        AircraftStructure(blueprint.get()).updateAircraft(standardWheel);
        require(standardWheel.installedGear == 1 && (standardWheel.standardGear & 1u) && standardWheel.steerableGear == 1 &&
                std::abs(blueprint->layout().wheels[0].strut - 1.0f) < 0.001f,
                "The selected wheel did not take its steering and strut length");
        tap(GLFW_KEY_V);
        dragRing(blueprint->mountPosition(*first), 2);
        require(std::abs(blueprint->layout().wheels[0].rotation.z) > 0.05f, "The Z ring did not rotate the selected wheel");
        TemporaryBlueprint blankSave;
        blueprint->save(blankSave.path);
        const auto blank = AircraftBlueprint::load(blankSave.path);
        Aircraft emptyEquipment;
        AircraftStructure(&blank).updateAircraft(emptyEquipment);
        require(blank.count() == engineVoxels && emptyEquipment.integrity.engine == 1 && emptyEquipment.aero.engines.empty() &&
                emptyEquipment.wheelCount == 1 && emptyEquipment.gearRotations[0] == blueprint->layout().wheels[0].rotation,
                "The loaded design lost the wheel rotation or gained stock equipment");
    }

    void exerciseAircraftModules()
    {
        AircraftBlueprint blueprint;
        const auto engine = blueprint.cellAt({0.05f, 0.05f, -3.35f});
        const auto wheel = blueprint.cellAt({0.35f, -0.15f, -3.05f});
        const glm::vec3 hingeStart{-1.05f, 0.15f, 3.15f}, hingeEnd{1.05f, 0.15f, 3.15f};
        require(blueprint.removePropeller(0) && blueprint.addPropeller({engine, {1, 0, 0}, {-1, 0, 0}}) &&
                blueprint.addWheel({wheel, 0.95f, true, true}), "Could not place the aircraft modules");
        blueprint.control(2).hinge = std::array{hingeStart, hingeEnd};
        require(analyzeAircraft(blueprint).flightReady, "A connected authored hinge made the aircraft unlaunchable");
        const auto addedBody = blueprint.cellAt({0.05f, 0.05f, 3.95f});
        require(blueprint.setVoxel(addedBody, encodeVoxel(BlockType::frame, 2)), "Could not extend the fuselage");
        require(analyzeAircraft(blueprint).flightReady, "Adding a supported fuselage voxel made the plane unlaunchable");
        TemporaryBlueprint savedModules;
        blueprint.save(savedModules.path);
        const auto loaded = AircraftBlueprint::load(savedModules.path);
        require(loaded.snapshot() == blueprint.snapshot(), "Blueprint round trip lost the propeller, wheel, or hinge");

        entt::registry entities;
        FlightWorld world(entities, WorldMode::offline, false, &blueprint);
        auto& player = world.aircraft();
        const auto& frame = player.structure().part(0);
        const auto added = blueprint.center(addedBody);
        require(frame.get(glm::ivec3(glm::floor((added - frame.origin()) / frame.cellSize()))),
                "Test flight ignored the authored fuselage");
        const auto wheelIndex = blueprint.layout().wheels.size() - 1;
        const auto expectedHub = blueprint.center(wheel) + glm::vec3{0, -0.95f, 0};
        require(glm::distance(player.state().gearHubs[wheelIndex], expectedHub) < 0.0001f &&
                (player.state().steerableGear & (1u << wheelIndex)), "Test flight ignored authored wheel location or steering");
        const BodyState still{{{0, 1000, 0}}, {0, 0, 0}, {0, 0, 0}};
        auto state = player.state();
        state.enginePower = 1;
        FlightForceSamples samples;
        const auto force = calculateFlightForces(still, state, 0.0f, &samples).force;
        require(force.x < -2000 && std::abs(force.z) < 0.01f && glm::distance(samples.thrust, force) < 0.01f &&
                glm::distance(samples.thrustPoint, still.transform.position + blueprint.mountPosition(engine)) < 0.001f,
                "The installed propeller did not use its reversed thrust and mount");
        const auto pivot = player.structure().pivots()[3];
        require(glm::distance(pivot, (hingeStart + hingeEnd) * 0.5f) < 0.0001f &&
                std::abs(player.structure().controlRotation(3, {1, 0, 0}).x) > 0.1f,
                "The elevator did not use the authored hinge");

        const auto pose = world.bodyState(player).transform;
        const auto strike = pose.position + pose.rotation * blueprint.center(engine);
        player.crash({strike, {0, 1, 0}, 28, {0, -28, 0}});
        require(!player.state().crashed && player.state().integrity.engine < 0.2f && player.state().aero.engines[0].health == 0 &&
                    (player.state().failedGear & (1u << wheelIndex)),
                "A local impact did not wreck the engine and tear off its propeller and gear");
        world.resetAircraft();
        require(player.state().integrity.engine == 1 && !(player.state().failedGear & (1u << wheelIndex)),
                "Restart did not restore the authored modules");

        // Cutting the frame around the elevator's root releases it and its pitch control.
        AircraftStructure isolated(&blueprint);
        const auto& tail = isolated.part(0);
        const auto extent = tail.size();
        for (int z = 0; z < extent.z; ++z)
            for (int y = 0; y < extent.y; ++y)
                for (int x = 0; x < extent.x; ++x)
                {
                    const glm::ivec3 at{x, y, z};
                    const auto p = tail.center(at);
                    if (tail.get(at) && p.z > 3.05f && p.y > 0.0f && p.y < 0.35f) isolated.remove(0, at);
                }
        const auto fragments = isolated.separate();
        Aircraft disabled;
        isolated.updateAircraft(disabled);
        require(std::ranges::any_of(fragments, [](const AircraftFragment& fragment) { return fragment.part == 3; }) &&
                std::ranges::none_of(disabled.aero.strips, [](const AeroStrip& strip) { return strip.control == 2; }),
                "Removing the hinge support did not detach the elevator");

        // Rounds lost with an ammunition box leave the gun.
        const AircraftBlueprint stock;
        entt::registry armed;
        FlightWorld battle(armed, WorldMode::offline, false, &stock);
        std::vector<WorldSoundEvent> sounds;
        battle.setSoundSink([&](const WorldSoundEvent& event) { sounds.push_back(event); });
        auto& gunship = battle.aircraft();
        const auto aboard = battle.weapons().ammunition() + battle.weapons().reserveRounds().value_or(0);
        const auto& modules = gunship.structure().layout().modules;
        const auto box = static_cast<std::size_t>(std::ranges::find(modules, ModuleKind::ammo, &ModuleMount::kind) - modules.begin());
        const auto shipPose = battle.bodyState(gunship);
        const auto boxPoint = shipPose.transform.position + shipPose.transform.rotation * gunship.structure().moduleCenter(box);
        gunship.projectileImpact(boxPoint, {0, -1, 0}, shipPose.linearVelocity + glm::vec3{0, 800, 0}, 0.01f, 0.18f);
        battle.update(1.0f / 60);
        require(aboard > 0 && gunship.state().detonatedBoxes == 1 &&
                    battle.weapons().ammunition() + battle.weapons().reserveRounds().value_or(0) == 0,
                "The rounds of a detonated ammunition box stayed in the gun");
        require(std::ranges::count(sounds, WorldSound::explosion, &WorldSoundEvent::kind) == 1 &&
                    std::ranges::find(sounds, WorldSound::explosion, &WorldSoundEvent::kind)->strength == 1.0f,
                "The detonation did not play one full explosion sound");
    }

    void exerciseGuns(Renderer& renderer)
    {
        entt::registry entities;
        FlightWorld world(entities);
        auto& player = world.aircraft();
        auto& target = world.spawnAiAircraft();
        const auto voxels = target.structure().count();
        const auto dryMass = target.structure().mass();
        const auto ownVoxels = player.structure().count();
        BodyState movingStart{{{-20,1500,0}},{0,0,0},{0,0,0}};
        BodyState movingEnd{{{20,1500,0}},{0,0,0},{0,0,0}};
        require(target.traceProjectile({0,1500,3},{0,1500,-3},movingStart,movingEnd).has_value(),
                "Swept round missed an aircraft moving across its path");
        const auto testPoint=target.transform().position+target.transform().rotation*glm::vec3{4.2f,-0.12f,-0.2f};
        target.projectileImpact(testPoint,{0,1,0},{0,0,-760},0.01f,0.18f);
        target.commitDamage();
        const auto lightLoss=voxels-target.structure().count();
        require(lightLoss>0 && !target.state().crashed,"Light ammunition did not cause survivable local wing damage");
        target.reset();
        const auto heavyPoint=target.transform().position+target.transform().rotation*glm::vec3{4.2f,-0.12f,-0.2f};
        target.projectileImpact(heavyPoint,{0,1,0},{0,0,-760},0.04f,0.18f);
        target.commitDamage();
        require(voxels-target.structure().count()>lightLoss,"Higher-energy ammunition did not remove more structure");
        target.reset();
        world.physics().resetBody(player.entity(),{{0,1500,0}},{0,0,0},{0,0,0});
        world.physics().resetBody(target.entity(),{{0,1500,-100}},{0,0,0},{0,0,0});
        world.weapons().setTrigger(true);
        for (int i=0; i<30; ++i) world.update(PhysicsWorld::fixedStep);
        require(target.structure().count()<voxels && target.state().aero.mass<dryMass,
                "Gun hits did not remove AI aircraft structure and mass");
        require(player.structure().count()==ownVoxels,"Forward gun struck its own aircraft");
        const auto capacity = world.weapons().definition().ammunition;
        require(world.weapons().ammunition()<capacity && target.voxelDebrisCount()>0,"Gun hits did not consume ammo or emit physical chips");
        const auto pose=world.physics().bodyState(target.entity()).transform;
        PerspectiveCamera camera(glm::radians(64.0f),1,12000);
        const auto eye=pose.position+glm::vec3{8,5,18};
        camera.lookAt(eye,pose.position);
        RenderQueue queue;
        collectRenderItems(entities,queue);
        const RenderView view{960,540,camera.projection(960.0f/540),camera.view(),eye};
        renderer.renderScene(queue,{}, {},view);
        renderer.renderParticles(entities,view);
        glFinish();
        require(glGetError()==GL_NO_ERROR,"Gun tracers or aircraft damage failed to render");

        world.resetAircraft();
        require(world.weapons().ammunition()==capacity && world.weapons().projectiles().empty(),"Restart did not rearm and clear rounds");
        const float top=world.terrain().heightAt(66,66);
        const auto down=glm::angleAxis(-glm::half_pi<float>(),glm::vec3{1,0,0});
        world.physics().resetBody(player.entity(),{{66,top+30,66},down},{0,0,0},{0,0,0});
        world.weapons().setTrigger(true);
        for (int i=0; i<10; ++i) world.update(PhysicsWorld::fixedStep);
        require(world.terrain().chunkRevision(Terrain::chunkAt(66,66))>0,"Gun hit did not edit terrain through the world");
        require(!world.terrain().solidAt({66,top-0.25f,66}),"Terrain still solid at the bullet strike");

        // Destroy the shooter while a round is in flight, then continue simulation.
        const auto body=world.physics().bodyState(player.entity());
        player.projectileImpact(body.transform.position,{0,1,0},{0,0,-760},0.01f,0.18f);
        player.crash({body.transform.position,{0,1,0},1000,{0,-1000,0}});
        world.weapons().setTrigger(false);
        world.update(PhysicsWorld::fixedStep);
        world.resetAircraft();
        require(!player.state().crashed && world.weapons().ammunition()==capacity,"Damaged shooter could not restart");
        std::cout<<"Gun hits cut AI structure, emit chips, edit terrain, render, and rearm on restart\n";
    }

    void exerciseLookAround(Window& window, Renderer& renderer)
    {
        FlightScene scene;
        MainMenuSettings menuSettings;
        SceneManager scenes;
        entt::entity player = entt::null;
        float nearest = 10000;
        for (const auto entity : scene.registry().view<Aircraft, Transform>())
        {
            const float range = glm::distance(scene.camera().position(), scene.registry().get<Transform>(entity).position);
            if (range < nearest) { nearest = range; player = entity; }
        }
        const auto originalAim = scene.registry().get<Aircraft>(player).aim;
        const auto originalEye = scene.camera().position();
        const auto handle = glfwGetCurrentContext();
        const auto key = glfwSetKeyCallback(handle, nullptr);
        const auto cursor = glfwSetCursorPosCallback(handle, nullptr);
        require(key && cursor, "Window is missing keyboard or mouse callbacks");
        glfwSetKeyCallback(handle, key);
        glfwSetCursorPosCallback(handle, cursor);
        auto position = window.input().cursorPosition();
        const auto frame = [&](float seconds = 0) {
            window.pollEvents();
            scene.update({window.input(),seconds,0,true,960,540,scenes});
        };
        const auto normalProjection = scene.camera().projection(960.0f/540);
        for (const float zoom : {1.5f,2.5f,1.0f})
        {
            key(handle, GLFW_KEY_V, 0, GLFW_PRESS, 0);
            frame();
            require(std::abs(scene.camera().projection(960.0f/540)[1][1]/normalProjection[1][1]-zoom) < 0.0001f,
                    "V did not cycle through camera zoom levels");
            require(scene.registry().get<Aircraft>(player).aim == originalAim && scene.camera().position() == originalEye,
                    "V zoom changed the steering target or detached the camera");
            key(handle, GLFW_KEY_V, 0, GLFW_RELEASE, 0);
            frame();
        }
        key(handle, GLFW_KEY_V, 0, GLFW_PRESS, 0);
        frame();
        key(handle, GLFW_KEY_V, 0, GLFW_RELEASE, 0);
        key(handle, GLFW_KEY_Z, 0, GLFW_PRESS, 0);
        frame();
        require(std::abs(scene.camera().projection(960.0f/540)[1][1]/normalProjection[1][1]-4.0f) < 0.0001f,
                "Holding Z did not enable aiming zoom");
        require(scene.registry().get<Aircraft>(player).aim == originalAim && scene.camera().position() == originalEye,
                "Aiming zoom moved the flight target or camera position");
        renderer.renderScene(scene,960,540);
        glFinish();
        require(glGetError() == GL_NO_ERROR, "Aiming zoom rendering produced an OpenGL error");
        key(handle, GLFW_KEY_Z, 0, GLFW_RELEASE, 0);
        frame();
        require(std::abs(scene.camera().projection(960.0f/540)[1][1]/normalProjection[1][1]-1.5f) < 0.0001f,
                "Releasing Z did not restore the previous V zoom");
        for (int i=0; i<2; ++i)
        {
            key(handle, GLFW_KEY_V, 0, GLFW_PRESS, 0);
            frame();
            key(handle, GLFW_KEY_V, 0, GLFW_RELEASE, 0);
            frame();
        }
        key(handle, GLFW_KEY_C, 0, GLFW_PRESS, 0);
        position += glm::dvec2{600,-150};
        cursor(handle, position.x, position.y);
        frame();
        require(glm::distance(scene.camera().position(), originalEye) > 25, "Holding C did not move the camera around the airplane");
        require(scene.registry().get<Aircraft>(player).aim == originalAim, "C free look moved the flight-path target");
        renderer.renderScene(scene,960,540);
        glFinish();
        require(glGetError() == GL_NO_ERROR, "Free-look scene rendering produced an OpenGL error");

        key(handle, GLFW_KEY_C, 0, GLFW_RELEASE, 0);
        position += glm::dvec2{100,50};
        cursor(handle, position.x, position.y);
        frame();
        require(scene.registry().get<Aircraft>(player).aim == originalAim, "Mouse motion on C release leaked into the flight target");
        position += glm::dvec2{25,0};
        cursor(handle, position.x, position.y);
        frame();
        const auto aim = scene.registry().get<Aircraft>(player).aim;
        require(glm::distance(aim, originalAim) > 0.001f, "Mouse steering did not resume after releasing C");
        const auto right = scene.registry().get<Transform>(player).rotation * glm::vec3{1,0,0};
        require(glm::dot(aim - originalAim, right) > 0, "Camera return redirected mouse steering away from the chase frame");
        std::cout << "C free look preserves aim, ignores release-frame motion, renders, and resumes normal steering\n";

        const auto mouseButton = glfwSetMouseButtonCallback(handle, nullptr);
        require(mouseButton != nullptr, "Window is missing its mouse button callback");
        glfwSetMouseButtonCallback(handle, mouseButton);
        mouseButton(handle, GLFW_MOUSE_BUTTON_LEFT, GLFW_PRESS, 0);
        frame(PhysicsWorld::fixedStep);
        mouseButton(handle, GLFW_MOUSE_BUTTON_LEFT, GLFW_RELEASE, 0);
        frame();
        const auto& camera = scene.camera();
        const RenderView view{960,540,camera.projection(960.0f/540),camera.view(),camera.position()};
        UiCanvas readyHud, reloadHud;
        auto& state = scene.registry().get<Aircraft>(player);
        state.throttle = 0.31f;
        scene.uiLayers().front()(readyHud, view);
        key(handle, GLFW_KEY_R, 0, GLFW_PRESS, 0);
        frame();
        scene.uiLayers().front()(reloadHud, view);
        require(state.throttle == 0.31f && reloadHud.vertices().size() > readyHud.vertices().size(),
                "R reset a flying aircraft or failed to show its reload cue");
        key(handle, GLFW_KEY_R, 0, GLFW_RELEASE, 0);
        frame();
        state.crashed = true;
        key(handle, GLFW_KEY_R, 0, GLFW_PRESS, 0);
        frame();
        require(!state.crashed && state.throttle == Aircraft{}.throttle, "R did not reset a crashed aircraft");
        key(handle, GLFW_KEY_R, 0, GLFW_RELEASE, 0);
        frame();

        const auto tap = [&](int code, float seconds = 0) {
            key(handle, code, 0, GLFW_PRESS, 0);
            key(handle, code, 0, GLFW_RELEASE, 0);
            frame(seconds);
        };
        const auto playerPosition = scene.registry().get<Transform>(player).position;
        tap(GLFW_KEY_ESCAPE, PhysicsWorld::fixedStep);
        require(!scene.capturesCursor(), "Opening the pause menu did not release the cursor");
        frame(0.1f);
        require(scene.registry().get<Transform>(player).position == playerPosition,
                "Offline simulation moved while the pause menu was open");
        renderer.renderScene(scene, 960, 540);
        require(glGetError() == GL_NO_ERROR, "Pause menu rendering produced an OpenGL error");

        cursor(handle, 480, 250);
        mouseButton(handle, GLFW_MOUSE_BUTTON_LEFT, GLFW_PRESS, 0);
        frame();
        require(!scene.capturesCursor(), "Pressing Resume captured the cursor before the click ended");
        mouseButton(handle, GLFW_MOUSE_BUTTON_LEFT, GLFW_RELEASE, 0);
        frame(PhysicsWorld::fixedStep);
        require(scene.capturesCursor() && scene.registry().get<Transform>(player).position != playerPosition,
                "Resume did not restart offline simulation and request cursor capture");

        scenes.registerScene(std::string(mainMenuSceneId), [&] {
            return std::make_unique<MainMenuScene>(menuSettings, [](WorldMode, const std::string&, std::uint16_t) {});
        });
        tap(GLFW_KEY_ESCAPE);
        tap(GLFW_KEY_DOWN);
        tap(GLFW_KEY_ENTER);
        require(scenes.applyPendingChange() && scenes.activeName() == mainMenuSceneId,
                "Disconnect did not request the main menu");
    }

    void exerciseAutonomousAircraft(Window& window, Renderer& renderer, const char* capturePath)
    {
        FlightScene scene;
        SceneManager scenes;
        auto aircraft = scene.registry().view<Aircraft, Transform>();
        require(aircraft.size_hint() == 2, "Flight scene did not spawn a player and an AI airplane");
        entt::entity ai = entt::null;
        float farthest = 0;
        for (const auto entity : aircraft)
        {
            const float distance = glm::distance(scene.camera().position(), aircraft.get<Transform>(entity).position);
            if (distance > farthest) { farthest = distance; ai = entity; }
        }
        require(ai != entt::null && farthest > 1000, "AI airplane did not spawn ahead of the player");
        const auto initial = scene.registry().get<Transform>(ai).position;
        const RenderView view{960,540,scene.camera().projection(960.0f/540),scene.camera().view(),scene.camera().position()};
        const auto& targetLayer = scene.uiLayers()[2];
        UiCanvas marker;
        targetLayer(marker, view);
        require(!marker.vertices().empty(), "AI marker is not visible from the initial chase camera");
        entt::entity player = entt::null;
        for (const auto entity : aircraft) if (entity != ai) player = entity;
        const auto aim = glm::normalize(initial - scene.camera().position());
        scene.registry().get<Aircraft>(player).aim = aim;
        const auto clickMiddle = [&] {
            const auto handle = glfwGetCurrentContext();
            const auto callback = glfwSetMouseButtonCallback(handle, nullptr);
            require(callback != nullptr, "Window did not install its mouse input callback");
            glfwSetMouseButtonCallback(handle, callback);
            callback(handle, GLFW_MOUSE_BUTTON_MIDDLE, GLFW_PRESS, 0);
            window.pollEvents();
            scene.update({window.input(),0,0,true,960,540,scenes});
            callback(handle, GLFW_MOUSE_BUTTON_MIDDLE, GLFW_RELEASE, 0);
            window.pollEvents();
        };
        const auto redTargetUi = [&] {
            UiCanvas canvas;
            targetLayer(canvas, view);
            return std::any_of(canvas.vertices().begin(), canvas.vertices().end(), [](const UiVertex& vertex) {
                return vertex.color.r > 0.9f && vertex.color.g < 0.3f;
            });
        };
        clickMiddle();
        require(redTargetUi(), "Middle mouse designation did not lock the AI and turn its UI red");
        require(glm::length(scene.registry().get<Aircraft>(player).aim - aim) < 0.0001f,
                "Target lock changed the player's steering aim");
        renderer.renderScene(scene, 960, 540);
        glFinish();
        require(glGetError() == GL_NO_ERROR, "AI scene or marker rendering produced an OpenGL error");
        if (capturePath)
        {
            std::vector<unsigned char> pixels(960*540*3);
            glPixelStorei(GL_PACK_ALIGNMENT,1);
            glReadPixels(0,0,960,540,GL_RGB,GL_UNSIGNED_BYTE,pixels.data());
            std::ofstream output(std::string(capturePath)+".ai.ppm", std::ios::binary);
            output << "P6\n960 540\n255\n";
            for (int y=539; y>=0; --y) output.write(reinterpret_cast<const char*>(pixels.data()+y*960*3),960*3);
        }
        clickMiddle();
        require(!redTargetUi(), "Second middle click on the target did not release the lock");
        clickMiddle();
        for (int frame = 0; frame < 20 * 60; ++frame)
            scene.update({window.input(),1.0f/60,frame/60.0f,false,960,540,scenes});
        const auto& state = scene.registry().get<Aircraft>(ai);
        const auto position = scene.registry().get<Transform>(ai).position;
        require(!state.crashed && !state.obliterated && state.currentMass > Aircraft::mass - 0.1f,
                "AI airplane took damage during autonomous flight in the real scene");
        require(glm::distance(initial, position) > 500, "AI airplane did not patrol in the flight scene");
        require(!state.keyboardSteering && state.manualRoll == 0 && state.manualPitch == 0,
                "AI airplane received player controls");
        std::cout << "AI airplane spawned in view, rendered, accepted MMB lock/release, and patrolled independently for 20 seconds\n";
    }

    void exerciseFatalDive(Renderer& renderer, const char* capturePath)
    {
        entt::registry entities;
        FlightWorld world(entities);
        auto& aircraft=world.aircraft();
        double worstUpdate=0;
        double worstImpact=0;
        for (const float speed : {90.0f,160.0f,240.0f})
        {
            aircraft.reset();
            std::size_t total=0;
            for (std::size_t i=0; i<aircraft.structure().partCount(); ++i) total+=aircraft.structure().part(i).count();
            const glm::vec3 position{128,world.terrain().heightAt(128,128)+45,128};
            const auto rotation=glm::angleAxis(glm::radians(-90.0f),glm::vec3{1,0,0});
            aircraft.state().throttle=aircraft.state().enginePower=0;
            world.physics().resetBody(aircraft.entity(),{position,rotation},{0,-speed,0},glm::vec3{0});
            for (int step=0; step<240 && !aircraft.state().obliterated; ++step)
            {
                const auto start=std::chrono::steady_clock::now();
                world.update(1.0f/60);
                const double elapsed=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-start).count();
                worstUpdate=std::max(worstUpdate,elapsed);
                if (aircraft.state().obliterated) worstImpact=std::max(worstImpact,elapsed);
            }
            // The airframe is crushed progressively; torn-off wings and tail may leave as rigid wreckage.
            require(aircraft.state().crashed && aircraft.state().obliterated,"High-speed nose-first dive failed to destroy the airplane");
            require(aircraft.voxelDebrisCount()>total/2 && aircraft.voxelDebrisCount()<=total,"High-speed dive did not crush most of the aircraft into debris");
            require(world.physics().dynamicBodyPositions().size()==1+aircraft.debrisCount(),"Fatal dive left an aircraft collider");
            for (std::size_t i=0; i<aircraft.structure().partCount(); ++i) require(aircraft.structure().part(i).count()==0,"Fatal dive left an intact aircraft part");
            RenderQueue remaining;
            collectRenderItems(entities,remaining);
            require(remaining.size()==1+aircraft.debrisCount(),"Fatal dive retained visible aircraft geometry");
            const auto impact=world.crashPoint();
            const auto coord=Terrain::chunkAt(impact.x,impact.z);
            const auto revision=world.terrain().chunkRevision(coord);
            // Continue running after impact; the old tests stopped at the first cut,
            // hiding repeated crater rebuilds and catch-up stalls in the wreck.
            for (int step=0; step<120; ++step)
            {
                const auto start=std::chrono::steady_clock::now();
                world.update(1.0f/60);
                worstUpdate=std::max(worstUpdate,std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-start).count());
            }
            require(world.terrain().chunkRevision(coord)==revision,"Obliterated airplane kept carving terrain");
            require(world.physics().dynamicBodyPositions().size()==1+aircraft.debrisCount(),"Fatal voxel debris entered rigid-body terrain streaming");
            SceneEnvironment environment;
            environment.sky.color={0.25f,0.4f,0.55f};
            const auto eye=impact+glm::vec3{30,28,42};
            PerspectiveCamera camera(glm::radians(64.0f),0.1f,300);
            camera.lookAt(eye,impact+glm::vec3{0,8,0});
            const RenderView view{960,540,camera.projection(960.0f/540),camera.view(),eye};
            renderer.renderScene(remaining,{},environment,view);
            renderer.renderParticles(entities,view);
            glFinish();
            require(glGetError()==GL_NO_ERROR,"Instanced voxel debris rendering produced an OpenGL error");
            if (capturePath && speed==160)
            {
                std::vector<unsigned char> pixels(960*540*3);
                glPixelStorei(GL_PACK_ALIGNMENT,1);
                glReadPixels(0,0,960,540,GL_RGB,GL_UNSIGNED_BYTE,pixels.data());
                std::ofstream output(std::string(capturePath)+".fatal.ppm",std::ios::binary);
                output<<"P6\n960 540\n255\n";
                for (int y=539; y>=0; --y) output.write(reinterpret_cast<const char*>(pixels.data()+y*960*3),960*3);
            }
        }
        // A multi-second wall-clock stall must return within the fixed-step budget.
        world.update(3);
        aircraft.reset();
        require(!aircraft.state().crashed && !aircraft.state().obliterated && aircraft.voxelDebrisCount()==0 &&
                world.physics().dynamicBodyPositions().size()==2,"Restart failed after fatal destruction");
        world.update(1.0f/60);
        // Destroying the core breaks the aircraft apart into rigid pieces instead of a cloud of voxels.
        const auto body=world.physics().bodyState(aircraft.entity());
        aircraft.crash({body.transform.position,{0,1,0},60,{0,-60,0}});
        require(aircraft.state().crashed && aircraft.state().obliterated && aircraft.debrisCount()>=2 &&
                world.physics().dynamicBodyPositions().size()==1+aircraft.debrisCount(),
                "Destroying the core did not break the aircraft into rigid wreckage");
        const auto count=aircraft.voxelDebrisCount();
        aircraft.crash({body.transform.position,{0,1,0},240,{0,-240,0}});
        require(aircraft.voxelDebrisCount()==count,"Hits on a destroyed aircraft duplicated debris");
        world.update(1.0f/60);
        aircraft.reset();
        std::cout<<"90/160/240 m/s fatal dives: worst impact "<<worstImpact<<" ms; worst update including collider streaming "<<worstUpdate<<" ms\n";
    }

    void exerciseFlight(Window& window, Renderer& renderer, const char* capturePath)
    {
        entt::registry entities;
        FlightWorld world(entities);
        PerspectiveCamera sceneCamera(glm::radians(64.0f), 1.0f, 1850.0f);
        FlightCamera camera(world.terrain(), sceneCamera);
        auto& aircraft = world.aircraft();
        camera.resetChase(aircraft.state().aim);
        camera.updateChase(aircraft.transform(), aircraft.state(), world.crashPoint(), 0);
        RenderQueue parts;
        collectRenderItems(entities, parts);
        constexpr std::size_t aircraftAndCubeMeshes = 10; // Airframe with wings, four control surfaces, propeller, three wheels, cube.
        require(parts.size() == aircraftAndCubeMeshes, "Aircraft parts, wheels and cube are not ordinary mesh-renderer entities");
        const auto voxelIndexCount = [&](std::size_t part) {
            return aircraft.structure().part(part).mesh(AirplaneMesh::voxelColors()).indices.size();
        };
        const auto initialAirframe = entities.get<MeshRenderer>(aircraft.entity()).mesh;
        require(initialAirframe && static_cast<std::size_t>(initialAirframe->indexCount()) == voxelIndexCount(0),
                "Intact stock airframe does not use its voxel mesh");
        for (std::size_t i = 0; i < aircraft.surfaces().size(); ++i)
        {
            const auto& mesh = entities.get<MeshRenderer>(aircraft.surfaces()[i]).mesh;
            require(mesh && static_cast<std::size_t>(mesh->indexCount()) == voxelIndexCount(i + 1),
                    "Intact stock control surface does not use its voxel mesh");
        }
        std::map<std::uint64_t, glm::mat4> initialModels;
        for (const auto& part : parts) initialModels.emplace(part.mesh.id(), part.model);
        aircraft.state().surfaces = {0.1f,0.2f,0.05f};
        aircraft.animate();
        parts.clear();
        collectRenderItems(entities, parts);
        int animated = 0;
        for (const auto& part : parts) if (initialModels.at(part.mesh.id()) != part.model) ++animated;
        require(animated == 4, "Control surface animation did not update four entity transforms");

        FlightControls controls;
        const auto handle = glfwGetCurrentContext();
        const auto key = glfwSetKeyCallback(handle, nullptr);
        require(key != nullptr, "Window is missing its keyboard callback");
        glfwSetKeyCallback(handle, key);
        auto rotation = aircraft.transform().rotation;
        const auto updateControls = [&](glm::vec2 mouse = {}) {
            window.pollEvents();
            controls.update(aircraft.state(), rotation, camera.steeringCamera(), window.input(), 1.0f/60, mouse, 320, 240);
        };
        auto& state = aircraft.state();
        const auto originalAim = state.aim;
        key(handle, GLFW_KEY_D, 0, GLFW_PRESS, 0);
        updateControls({25, 0});
        require(state.manualRoll == 1.0f && !state.keyboardSteering && state.aim != originalAim &&
                state.steeringDirection(rotation) == state.aim,
                "Manual roll interrupted cursor steering");

        for (const int pitchKey : {GLFW_KEY_W, GLFW_KEY_S})
        {
            key(handle, pitchKey, 0, GLFW_PRESS, 0);
            updateControls({20, 0});
            const float pitch = pitchKey == GLFW_KEY_W ? -1.0f : 1.0f;
            require(state.pitchAimLocked && state.keyboardSteering && state.manualPitch == pitch &&
                    state.aim == rotation * glm::vec3{0,0,-1}, "Manual pitch did not lock the cursor target to the nose");

            rotation *= glm::angleAxis(0.15f * pitch, glm::vec3{1,0,0});
            const auto nose = rotation * glm::vec3{0,0,-1};
            const auto& view = camera.camera();
            const auto projection = view.projection(4.0f/3.0f) * view.view();
            UiCanvas lockedHud, noseHud;
            const FlightHud hud;
            hud.build(lockedHud, projection, 320, 240, state, rotation, 380);
            auto noseState = state;
            noseState.pitchAimLocked = false;
            noseState.aim = nose;
            hud.build(noseHud, projection, 320, 240, noseState, rotation, 380);
            require(std::ranges::equal(lockedHud.vertices(), noseHud.vertices(), [](const UiVertex& a, const UiVertex& b) {
                return a.position == b.position && a.color == b.color;
            }), "Locked HUD ring did not track the latest aircraft orientation");

            key(handle, pitchKey, 0, GLFW_RELEASE, 0);
            updateControls();
            require(!state.pitchAimLocked && !state.keyboardSteering && state.aim == nose,
                    "Releasing manual pitch did not resume steering from the nose");
            updateControls({25, 0});
            require(state.aim != nose, "Mouse steering did not resume after releasing manual pitch");
        }

        key(handle, GLFW_KEY_Q, 0, GLFW_PRESS, 0);
        const auto aimBeforeRudder = state.aim;
        updateControls({20, 0});
        require(state.keyboardSteering && !state.pitchAimLocked && state.aim != aimBeforeRudder,
                "Rudder did not override steering while keeping the cursor movable");
        const auto queuedAim = state.aim;
        key(handle, GLFW_KEY_C, 0, GLFW_PRESS, 0);
        key(handle, GLFW_KEY_Q, 0, GLFW_RELEASE, 0);
        updateControls({25, 0});
        require(!state.keyboardSteering && state.manualRoll == 1.0f && state.aim == queuedAim,
                "Releasing rudder during free look did not restore the stored cursor target");
        key(handle, GLFW_KEY_C, 0, GLFW_RELEASE, 0);
        key(handle, GLFW_KEY_D, 0, GLFW_RELEASE, 0);
        updateControls();
        state.aim = originalAim;

        SceneEnvironment environment;
        environment.ambientLight = glm::vec3{0.48f};
        environment.sky.color = {0.62f,0.76f,0.87f};
        SceneLighting lights;
        lights.directional.direction = glm::normalize(glm::vec3{0.72f,-0.55f,0.42f});
        lights.directional.color = glm::vec3{0.52f};
        lights.directional.shadowExtent = 480;
        lights.directional.shadows = {256,850,64,1.5f,2};
        RenderQueue queue;
        const auto draw = [&](bool wireframe) {
            const auto& eye = camera.camera().position();
            world.streamTerrain(eye);
            lights.directional.shadowCenter = {eye.x,world.terrain().heightAt(eye.x,eye.z)+100,eye.z};
            queue.clear();
            world.submitTerrain(queue,wireframe);
            collectRenderItems(entities,queue);
            const auto projection = camera.camera().projection(320.0f/240);
            renderer.renderScene(queue,lights,environment,{320,240,projection,camera.camera().view(),eye});
            renderer.renderParticles(entities,{320,240,projection,camera.camera().view(),eye});
            glFinish();
            require(glGetError() == GL_NO_ERROR,"Flight mesh/material/effects rendering produced an OpenGL error");
        };
        draw(false);
        // A local wingtip cut must remain flyable, render its new silhouette, and reset cleanly.
        const auto body=world.physics().bodyState(aircraft.entity());
        const auto tip=body.transform.position+body.transform.rotation*glm::vec3{4.2f,-0.12f,-0.2f};
        aircraft.crash({tip,{0,1,0},18,{0,-18,0}});
        require(!aircraft.state().crashed && aircraft.state().integrity.wingFraction(1)<0.999f,
                "Wingtip damage did not preserve partial flight");
        require(aircraft.state().integrity.wingFraction(0)>0.999f,"Wingtip damage removed the opposite wing");
        require(entities.get<MeshRenderer>(aircraft.entity()).mesh != initialAirframe,
                "Wingtip damage did not rebuild the airframe voxel mesh");
        camera.updateChase(aircraft.transform(),aircraft.state(),world.crashPoint(),0);
        draw(false);
        // Sever a spar and render the independent voxel fragment.
        const auto spar=body.transform.position+body.transform.rotation*glm::vec3{1.5f,-0.12f,-0.1f};
        aircraft.crash({spar,{0,1,0},48,{0,-48,0}});
        require(aircraft.debrisCount()>0,"Severed wing produced no rigid debris");
        draw(true);
        if (capturePath)
        {
            RenderQueue closeup;
            collectRenderItems(entities,closeup);
            const auto center=aircraft.transform().position;
            const auto eye=center+aircraft.transform().rotation*glm::vec3{8,5,8};
            sceneCamera.lookAt(eye,center);
            const auto projection=sceneCamera.projection(960.0f/540);
            renderer.renderScene(closeup,lights,environment,{960,540,projection,sceneCamera.view(),eye});
            glFinish();
            std::vector<unsigned char> pixels(960*540*3);
            glPixelStorei(GL_PACK_ALIGNMENT,1);
            glReadPixels(0,0,960,540,GL_RGB,GL_UNSIGNED_BYTE,pixels.data());
            std::ofstream output(capturePath,std::ios::binary);
            output<<"P6\n960 540\n255\n";
            for (int y=539; y>=0; --y) output.write(reinterpret_cast<const char*>(pixels.data()+y*960*3),960*3);
            require(output.good(),"Could not save aircraft damage preview");
        }
        aircraft.updateDebris(17);
        require(aircraft.debrisCount()==0 && world.physics().dynamicBodyPositions().size()==2,"Expired debris retained physics bodies");
        aircraft.reset();
        const Terrain baseline(42617u);
        const glm::vec3 position{66,world.terrain().heightAt(66,66)+25,66};
        aircraft.state().throttle = 0;
        world.physics().resetBody(aircraft.entity(), {position}, {0,-70,0}, glm::vec3{0});
        const auto dryMass = aircraft.structure().mass();
        for (int step=0; step<240 && aircraft.state().aero.mass>dryMass-0.1f; ++step) world.update(1.0f/120);
        require(aircraft.state().aero.mass<dryMass-0.1f,"Terrain impact did not remove aircraft voxels");
        require(aircraft.debrisCount()<=48,"Crash exceeded the debris body budget");
        for (const auto surface : aircraft.surfaces())
        {
            require(entities.get<Parent>(surface).entity==aircraft.entity(),"Control surface lost its parent");
            require(entities.all_of<MeshRenderer>(surface),"Crash removed the control surface's mesh renderer");
        }
        const auto point = world.crashPoint();
        require(world.terrain().heightAt(point.x,point.z) < baseline.heightAt(point.x,point.z)-0.5f,
                "Crash did not carve the terrain");
        camera.updateChase(aircraft.transform(),aircraft.state(),point,1.0f/60);
        draw(true);
        parts.clear();
        collectRenderItems(entities,parts);
        require(parts.size()<=aircraftAndCubeMeshes+aircraft.debrisCount(),"Crash duplicated mesh parts");
        aircraft.reset();
        require(!aircraft.state().crashed && world.physics().dynamicBodyPositions().size() == 2,
                "Reset did not restore the complete airplane rigid body");
        require(entities.get<MeshRenderer>(aircraft.entity()).mesh == initialAirframe,
                "Reset did not restore the intact voxel mesh");
        require(aircraft.state().integrity.wingFraction(0)>0.999f && aircraft.state().integrity.wingFraction(1)>0.999f,
                "Reset did not restore wing lift");
        camera.resetChase(aircraft.state().aim);
        camera.updateChase(aircraft.transform(),aircraft.state(),point,0);
        draw(false);
    }
}

int main(int argc, char** argv)
{
    try
    {
        require(Window::initializePlatform(),"Flight world tests require a display");
        glfwWindowHint(GLFW_VISIBLE,GLFW_FALSE);
        Window window(960,540,"Flight world tests");
        Renderer renderer;
        exerciseBombs(renderer);
        exerciseEngineSmoke();
        exerciseAircraftWorkshop(window, renderer);
        exerciseAircraftModules();
        exerciseGuns(renderer);
        exerciseLookAround(window,renderer);
        exerciseFlight(window,renderer,argc>1 ? argv[1] : nullptr);
        exerciseFatalDive(renderer,argc>1 ? argv[1] : nullptr);
        exerciseAutonomousAircraft(window,renderer,argc>1 ? argv[1] : nullptr);
        std::cout << "Aircraft hierarchy, animation, controls, terrain crash, particles, shadows, and reset passed\n";
        return EXIT_SUCCESS;
    }
    catch (const std::exception& error)
    {
        std::cerr << error.what() << '\n';
        return EXIT_FAILURE;
    }
}
