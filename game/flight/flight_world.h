#pragma once

#include <map>
#include <memory>
#include <optional>

#include "aircraft_autopilot.h"
#include "aircraft_instance.h"
#include "world/world.h"

class FlightWorld final : public World
{
public:
    explicit FlightWorld(entt::registry& entities, WorldMode mode = WorldMode::offline, bool runwayStart = false,
                         const AircraftBlueprint* blueprint = nullptr);
    ~FlightWorld() override;

    AircraftInstance& addPeerAircraft(std::uint32_t id, unsigned int spawnSlot = 0, bool player = true);
    void removePeerAircraft(std::uint32_t id);
    ProjectileWeapon& peerWeapons(std::uint32_t id) { return *weapon(peers_.at(id)->entity()); }
    void resetPeerAircraft(std::uint32_t id);

    void dropCube(const glm::vec3& position, const glm::vec3& forward);
    AircraftInstance& aircraft() { return *aircraft_; }
    const AircraftInstance& aircraft() const { return *aircraft_; }
    AircraftInstance& spawnAiAircraft();
    AircraftInstance* aiAircraft() { return aiAircraft_; }
    const AircraftInstance* aiAircraft() const { return aiAircraft_; }
    ProjectileWeapon& weapons() { return *weapon(aircraft().entity()); }
    const ProjectileWeapon& weapons() const { return *weapon(aircraft().entity()); }
    void resetAircraft();
    const glm::vec3& crashPoint() const { return impactPoint(aircraft().entity()); }

private:
    void updateControls() override;
    std::shared_ptr<Material> remoteAircraftMaterial() const;

    std::shared_ptr<Material> material_;
    AircraftInstance* aircraft_ = nullptr;
    AircraftInstance* aiAircraft_ = nullptr;
    std::map<std::uint32_t, AircraftInstance*> peers_;
    std::optional<AircraftAutopilot> autopilot_;
    entt::entity cube_ = entt::null;
};
