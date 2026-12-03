#include <algorithm>
#include <array>
#include <cmath>
#include <cstdlib>
#include <exception>
#include <iostream>
#include <stdexcept>

#include "flight/airplane_mesh.h"
#include "flight/flight_world.h"
#include "net/flight_session.h"
#include "net/udp_socket.h"
#include "platform/window.h"
#include "rendering/renderer.h"
#include "scene/scene_manager.h"
#include "scenes/flight_scene.h"
#include "ui/ui_canvas.h"
#include "terrain/airfield.h"

namespace
{
    constexpr float step = PhysicsWorld::fixedStep;

    void require(bool condition, const char* message)
    {
        if (!condition) throw std::runtime_error(message);
    }

    template<class Update, class Predicate>
    void advance(Update update, Predicate ready, const char* failure, int maxSteps = 180)
    {
        for (int i = 0; i < maxSteps; ++i)
        {
            update();
            if (ready()) return;
        }
        throw std::runtime_error(failure);
    }

    glm::vec3 center(const TerrainRemoval& edit)
    {
        return (glm::vec3{edit.x, edit.firstY, edit.z} + 0.5f) * Terrain::destructionVoxelSize;
    }

    entt::entity findAiReplica(entt::registry& entities)
    {
        for (const auto pilot : entities.view<Aircraft, ReplicatedVehiclePose>())
            if (!entities.all_of<PlayerAircraft>(pilot)) return pilot;
        return entt::null;
    }

    // Relay the real datagrams and drop the first delivery of each persistent edit type.
    class LossyLoopback
    {
    public:
        explicit LossyLoopback(std::uint16_t port) : authority_(UdpEndpoint::parse("localhost", port)) {}

        std::uint16_t port() const { return socket_.localPort(); }
        bool droppedBoth() const { return droppedDamage_ && droppedTerrain_; }
        bool droppedFeed() const { return droppedFeed_; }

        void relay()
        {
            std::array<std::uint8_t, 1201> bytes;
            UdpEndpoint from;
            while (const auto size = socket_.receive(from, bytes))
            {
                const auto packet = std::span{bytes}.first(size);
                if (from != authority_)
                {
                    client_ = from;
                    socket_.send(authority_, packet);
                    continue;
                }
                if (size < 5) continue;
                const auto message = packet[4]; // Message type follows the protocol ID.
                if (message == 5 && !std::exchange(droppedDamage_, true)) continue;
                if (message == 6 && !std::exchange(droppedTerrain_, true)) continue;
                if (message == 9 && !std::exchange(droppedFeed_, true)) continue;
                socket_.send(client_, packet);
            }
        }

    private:
        UdpSocket socket_{0};
        UdpEndpoint authority_;
        UdpEndpoint client_;
        bool droppedDamage_ = false;
        bool droppedTerrain_ = false;
        bool droppedFeed_ = false;
    };

    void testFeedHud(Window& window)
    {
        entt::registry entities;
        FlightWorld world(entities, WorldMode::dedicated);
        FlightHost host(world, 0, false);
        FlightScene scene(WorldMode::client, "localhost", host.port());
        SceneManager scenes;
        const auto update = [&] {
            host.receive();
            host.broadcast(step);
            scene.update({window.input(), step, 0, false, 640, 480, scenes});
        };
        const auto feedVisible = [&] {
            UiCanvas canvas;
            scene.uiLayers().back()(canvas, RenderView{640, 480});
            return !canvas.vertices().empty();
        };
        require(!feedVisible(), "Feed rendered before the client joined");
        const auto handle = glfwGetCurrentContext();
        const auto key = glfwSetKeyCallback(handle, nullptr);
        require(key != nullptr, "Window is missing its keyboard callback");
        glfwSetKeyCallback(handle, key);
        key(handle, GLFW_KEY_ESCAPE, 0, GLFW_PRESS, 0);
        key(handle, GLFW_KEY_ESCAPE, 0, GLFW_RELEASE, 0);
        window.pollEvents();
        update();
        window.pollEvents();
        require(!scene.capturesCursor(), "Escape did not open the multiplayer pause menu");
        advance(update, feedVisible, "Client stopped connecting while the pause menu was open");
        require(!scene.capturesCursor(), "Connecting closed the pause menu");
        scene.update({window.input(), 6.1f, 6.1f, false, 640, 480, scenes});
        require(!feedVisible(), "Connection notice did not expire");
    }

    void testSession(WorldMode mode)
    {
        entt::registry authorityEntities;
        FlightWorld authority(authorityEntities, mode);
        std::vector<FlightFeedEvent> hostFeed;
        FlightHost host(authority, 0, mode == WorldMode::host,
                        [&](FlightFeedEvent event) { hostFeed.push_back(event); });

        entt::registry clientEntities;
        FlightWorld clientWorld(clientEntities, WorldMode::client);
        std::vector<WorldSoundEvent> sounds;
        clientWorld.setSoundSink([&](const WorldSoundEvent& event) { sounds.push_back(event); });
        const auto heard = [&](WorldSound kind, entt::entity source = entt::null) {
            return std::ranges::any_of(sounds, [&](const auto& event) { return event.kind == kind && event.source == source; });
        };
        LossyLoopback relay(host.port());
        std::vector<FlightFeedEvent> clientFeed;
        FlightClient client(clientWorld, "localhost", relay.port(),
                            [&](FlightFeedEvent event) { clientFeed.push_back(event); });
        const auto countFeed = [](const auto& events, FlightFeedKind kind, bool local) {
            return std::ranges::count_if(events, [=](const auto& event) { return event.kind == kind && event.local == local; });
        };
        const auto update = [&] {
            relay.relay();
            host.receive();
            authority.update(step);
            host.broadcast(step);
            relay.relay();
            clientWorld.update(step);
            client.receive(step);
            client.sendControls(step);
        };
        advance(update, [&] { return client.connected(); }, "Client could not join");
        advance(update, [&] { return countFeed(clientFeed, FlightFeedKind::connected, true) == 1; },
                "Dropped connection notice was not resent");
        require(relay.droppedFeed() && countFeed(hostFeed, FlightFeedKind::connected, false) == 1,
                "Host did not report the join exactly once");

        entt::entity shooter = entt::null;
        for (const auto pilot : authorityEntities.view<PlayerAircraft>())
            if (mode == WorldMode::dedicated || pilot != authority.aircraft().entity()) shooter = pilot;
        require(shooter != entt::null, "Server did not spawn the client's aircraft");
        require(sounds.empty(), "Joining generated historical sound events");

        const auto aiReplica = findAiReplica(clientEntities);
        require(aiReplica != entt::null, "Client did not see the AI pilot");
        const auto firstAiPosition = clientEntities.get<Transform>(aiReplica).position;
        advance(update, [&] {
            return glm::distance(firstAiPosition, clientEntities.get<Transform>(aiReplica).position) > 5;
        }, "AI patrol movement did not replicate");

        auto& ai = *authority.aiAircraft();
        auto& plane = clientWorld.aircraft();
        plane.state().manualYaw = 1.0f;
        plane.state().keyboardSteering = true;
        advance(update, [&] {
            return authorityEntities.get<Aircraft>(shooter).manualYaw == 1.0f && plane.state().surfaces.rudder > 0.05f;
        }, "Client rudder input did not reach the authority and replicate its deflection");
        plane.state().manualYaw = 0.0f;
        plane.state().keyboardSteering = false;
        advance(update, [&] { return authorityEntities.get<Aircraft>(shooter).manualYaw == 0.0f; },
                "Client rudder release did not reach the authority");

        const glm::vec3 runway{Airfield::centerX, Airfield::elevation + LandingGear::parkedHeight, Airfield::startZ};
        authority.physics().resetBody(shooter, {runway}, {0, 0, -15}, glm::vec3{0});
        plane.state().throttle = 0.0f;
        plane.state().wheelBrake = true;
        advance(update, [&] {
            return authorityEntities.get<Aircraft>(shooter).wheelBrake && plane.state().grounded;
        }, "Client brakes or authoritative ground contact did not replicate");
        plane.state().wheelBrake = false;
        advance(update, [&] { return !authorityEntities.get<Aircraft>(shooter).wheelBrake; },
                "Client brake release did not reach the authority");

        const auto intactVoxels = ai.structure().count();
        const auto intactMesh = clientEntities.get<MeshRenderer>(aiReplica).mesh;
        const auto aim = glm::vec3{0, 0, -1};
        authority.physics().resetBody(shooter, {{64,1600,140}}, aim * 55.0f, glm::vec3{0});
        authority.physics().resetBody(ai.entity(), {{64,1600,40}}, aim * 55.0f, glm::vec3{0});
        plane.state().aim = aim;
        client.setTrigger(true);
        advance(update, [&] {
            return ai.structure().count() < intactVoxels &&
                clientWorld.weapons().ammunition() < clientWorld.weapons().definition().ammunition &&
                clientEntities.get<MeshRenderer>(aiReplica).mesh != intactMesh;
        }, "Client gun did not damage the AI or update its replica");

        require(heard(WorldSound::gun, plane.entity()) && heard(WorldSound::metal),
                "Client did not receive shot and metal-hit sound cues");

        const auto mask = ai.damageMask();
        AircraftStructure restored;
        std::vector<AircraftVoxel> chips;
        require(restored.applyDamageMask(mask, chips) && restored.damageMask() == ai.structure().damageMask(),
                "Damage mask did not preserve the exact set of removed aircraft voxels");
        require(chips.size() == intactVoxels - ai.structure().count(), "Damage mask did not identify the removed chips");

        const auto body = authority.bodyState(ai);
        // The stock fuel tank sits one cell above the belly.
        const auto& modules = ai.structure().layout().modules;
        const auto tank = static_cast<std::size_t>(std::ranges::find(modules, ModuleKind::fuel, &ModuleMount::kind) - modules.begin());
        const auto tankCenter = ai.structure().moduleCenter(tank);
        const auto worldPoint = [&](glm::vec3 offset) { return body.transform.position + body.transform.rotation * (tankCenter + offset); };
        const auto start = worldPoint({0, -2, 0});
        const auto end = worldPoint({0, 0, 0});
        const auto engineHit = ai.traceProjectile(start, end, body, body);
        require(engineHit.has_value(), "The stock aircraft fuel tank could not be hit");
        const auto fuelBeforeHit = ai.state().fuelLiters;
        ai.projectileImpact(glm::mix(start, end, engineHit->fraction), engineHit->normal,
                            body.linearVelocity + 800.0f * glm::normalize(end - start), 0.01f, 0.18f);
        advance(update, [&] {
            const auto& replica = clientEntities.get<Aircraft>(aiReplica);
            return replica.leakingTanks == 1 && replica.fuelLiters < fuelBeforeHit &&
                std::abs(*replica.fuelLiters - *ai.state().fuelLiters) < 0.1 &&
                std::abs(replica.currentMass - ai.state().currentMass) < 0.1f;
        }, "Fuel leak and remaining fuel did not replicate after a tank hit");

        const auto down = glm::angleAxis(-glm::half_pi<float>(), glm::vec3{1,0,0});
        const float gunTop = authority.terrain().heightAt(66,66);
        authority.physics().resetBody(shooter, {{66,gunTop+35,66},down}, glm::vec3{0}, glm::vec3{0});
        plane.state().aim = {0,-1,0};
        advance(update, [&] { return !authority.terrain().recordedEdits().empty(); }, "Client gun did not cut terrain", 36);
        client.setTrigger(false);
        const glm::vec3 bulletCut = center(authority.terrain().recordedEdits().front());
        require(Terrain{42617u}.solidAt(bulletCut), "Terrain test sampled an originally empty cell");
        advance(update, [&] { return !clientWorld.terrain().solidAt(bulletCut); }, "Bullet terrain damage did not replicate");

        require(heard(WorldSound::dirt), "Client did not receive the dirt-hit sound cue");
        client.requestReload();
        advance(update, [&] {
            return clientWorld.weapons().reloadProgress().has_value();
        }, "Host did not start the client's reload or replicate its progress");
        const auto reloadAmmo = clientWorld.weapons().ammunition();
        client.requestReset();
        advance(update, [&] {
            const auto progress = clientWorld.weapons().reloadProgress();
            return progress && *progress >= 0.5f;
        }, "Reload did not advance or a reset interrupted it while the aircraft was flying");
        require(clientWorld.weapons().ammunition() == reloadAmmo, "Client ammunition changed during the reload");
        advance(update, [&] {
            const auto& weapons = clientWorld.weapons();
            return !weapons.reloadProgress() && weapons.ammunition() == weapons.definition().ammunition;
        }, "Host did not finish the client's reload or replicate full ammunition");


        const float crashTop = authority.terrain().heightAt(-84,-84);
        authority.physics().resetBody(shooter, {{-84,crashTop+8,-84},down}, {0,-160,0}, glm::vec3{0});
        std::optional<glm::vec3> crater;
        advance(update, [&] {
            for (const auto& edit : authority.terrain().recordedEdits())
            {
                const auto point = center(edit);
                if (std::abs(point.x + 84) < 5 && std::abs(point.z + 84) < 5) crater = point;
            }
            return crater && !clientWorld.terrain().solidAt(*crater) && plane.structure().count() < intactVoxels;
        }, "Crash crater or player aircraft damage did not replicate");

        require(heard(WorldSound::crash), "Client did not receive the crash sound cue");
        require(relay.droppedBoth(), "Packet-loss test did not drop the expected damage and terrain packets");
        advance(update, [&] { return countFeed(clientFeed, FlightFeedKind::destroyed, true) == 1; },
                "Client did not receive its destruction notice");

        const auto recorded = authority.terrain().recordedEdits();
        const std::vector<TerrainRemoval> history(recorded.begin(), recorded.end());
        const auto expectedAiMesh = AirplaneMesh::uploadVoxels(ai.structure().part(0));
        entt::registry lateEntities;
        FlightWorld lateWorld(lateEntities, WorldMode::client);
        std::vector<FlightFeedEvent> lateFeed;
        std::optional<FlightClient> late;
        late.emplace(lateWorld, "localhost", host.port(), [&](FlightFeedEvent event) { lateFeed.push_back(event); });
        advance([&] {
            update();
            lateWorld.update(step);
            late->receive(step);
            late->sendControls(step);
        }, [&] {
            if (!late->connected() || lateFeed.empty()) return false;
            const auto lateAi = findAiReplica(lateEntities);
            if (lateAi == entt::null || lateEntities.get<MeshRenderer>(lateAi).mesh->indexCount() != expectedAiMesh->indexCount())
                return false;
            return std::ranges::none_of(history, [&](const auto& edit) { return lateWorld.terrain().solidAt(center(edit)); });
        }, "Late join did not receive the aircraft damage and terrain edits");
        require(lateFeed.size() == 1 && lateFeed.front().kind == FlightFeedKind::connected && lateFeed.front().local,
                "Late join received historical or duplicate notices");
        advance(update, [&] { return countFeed(clientFeed, FlightFeedKind::connected, false) == 1; },
                "Existing client did not see another pilot connect");
        late.reset();
        advance(update, [&] { return countFeed(clientFeed, FlightFeedKind::disconnected, false) == 1; },
                "Existing client did not see another pilot disconnect");
        require(countFeed(hostFeed, FlightFeedKind::disconnected, false) == 1,
                "Host did not report the departure exactly once");

        advance(update, [&] { return plane.state().crashed; }, "Crash state did not reach the client");
        client.requestReset();
        advance(update, [&] {
            return plane.structure().count() == intactVoxels && !plane.state().crashed &&
                   clientWorld.weapons().ammunition() == clientWorld.weapons().definition().ammunition;
        }, "Reset did not restore the aircraft and ammunition");
        require(!clientWorld.terrain().solidAt(*crater), "Aircraft reset erased the session's crater");
        require(countFeed(clientFeed, FlightFeedKind::connected, true) == 1 &&
                    countFeed(clientFeed, FlightFeedKind::destroyed, true) == 1 &&
                    countFeed(hostFeed, FlightFeedKind::destroyed, false) == 1,
                "Resent packets or a respawn duplicated a feed notice");
    }
}

int main()
{
    try
    {
        require(Window::initializePlatform(), "Multiplayer tests require a display");
        glfwWindowHint(GLFW_VISIBLE, GLFW_FALSE);
        Window window(640,480,"MineFlight multiplayer tests");
        Renderer renderer;
        testFeedHud(window);
        testSession(WorldMode::dedicated);
        testSession(WorldMode::host);
        std::cout << "Both multiplayer modes replicated AI, gun damage, craters, resets, and feed notices\n";
        return EXIT_SUCCESS;
    }
    catch (const std::exception& error)
    {
        std::cerr << error.what() << '\n';
        return EXIT_FAILURE;
    }
}
