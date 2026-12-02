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
                socket_.send(client_, packet);
            }
        }

    private:
        UdpSocket socket_{0};
        UdpEndpoint authority_;
        UdpEndpoint client_;
        bool droppedDamage_ = false;
        bool droppedTerrain_ = false;
    };

    void testSession(WorldMode mode)
    {
        entt::registry authorityEntities;
        FlightWorld authority(authorityEntities, mode);
        FlightHost host(authority, 0, mode == WorldMode::host);

        entt::registry clientEntities;
        FlightWorld clientWorld(clientEntities, WorldMode::client);
        std::vector<WorldSoundEvent> sounds;
        clientWorld.setSoundSink([&](const WorldSoundEvent& event) { sounds.push_back(event); });
        const auto heard = [&](WorldSound kind, entt::entity source = entt::null) {
            return std::ranges::any_of(sounds, [&](const auto& event) { return event.kind == kind && event.source == source; });
        };
        LossyLoopback relay(host.port());
        FlightClient client(clientWorld, "localhost", relay.port());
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

        const auto recorded = authority.terrain().recordedEdits();
        const std::vector<TerrainRemoval> history(recorded.begin(), recorded.end());
        const auto expectedAiMesh = AirplaneMesh::uploadVoxels(ai.structure().part(0));
        entt::registry lateEntities;
        FlightWorld lateWorld(lateEntities, WorldMode::client);
        FlightClient late(lateWorld, "localhost", host.port());
        advance([&] {
            update();
            lateWorld.update(step);
            late.receive(step);
            late.sendControls(step);
        }, [&] {
            if (!late.connected()) return false;
            const auto lateAi = findAiReplica(lateEntities);
            if (lateAi == entt::null || lateEntities.get<MeshRenderer>(lateAi).mesh->indexCount() != expectedAiMesh->indexCount())
                return false;
            return std::ranges::none_of(history, [&](const auto& edit) { return lateWorld.terrain().solidAt(center(edit)); });
        }, "Late join did not receive the aircraft damage and terrain edits");

        advance(update, [&] { return plane.state().crashed; }, "Crash state did not reach the client");
        client.requestReset();
        advance(update, [&] {
            return plane.structure().count() == intactVoxels && !plane.state().crashed &&
                   clientWorld.weapons().ammunition() == clientWorld.weapons().definition().ammunition;
        }, "Reset did not restore the aircraft and ammunition");
        require(!clientWorld.terrain().solidAt(*crater), "Aircraft reset erased the session's crater");
    }
}

int main()
{
    try
    {
        require(glfwInit(), "Multiplayer tests require a display");
        glfwWindowHint(GLFW_VISIBLE, GLFW_FALSE);
        Window window(640,480,"MineFlight multiplayer tests");
        Renderer renderer;
        testSession(WorldMode::dedicated);
        testSession(WorldMode::host);
        std::cout << "Both multiplayer modes replicated AI, gun damage, craters, and resets\n";
        return EXIT_SUCCESS;
    }
    catch (const std::exception& error)
    {
        std::cerr << error.what() << '\n';
        return EXIT_FAILURE;
    }
}
