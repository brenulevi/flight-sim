#pragma once

#include <map>
#include <memory>
#include <optional>

#include "aircraft_autopilot.h"
#include "aircraft_bomb.h"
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
    bool hasPylons() const { return bool(pylonMesh_); }
    int bombsAboard() const;
    BombType selectedBomb() const;
    void cycleBomb();
    bool releaseBomb();
    std::optional<BombImpact> predictBombImpact() const;
    void submitOrdnance(RenderQueue& queue) const;

private:
    void updateControls() override;
    void stepOrdnance() override;
    std::optional<std::size_t> nextBomb() const;
    void resetBombs();
    std::shared_ptr<Material> remoteAircraftMaterial() const;

    std::shared_ptr<Material> material_;
    AircraftInstance* aircraft_ = nullptr;
    AircraftInstance* aiAircraft_ = nullptr;
    std::map<std::uint32_t, AircraftInstance*> peers_;
    std::optional<AircraftAutopilot> autopilot_;
    std::shared_ptr<const Mesh> pylonMesh_;
    std::array<std::shared_ptr<const Mesh>, static_cast<std::size_t>(BombType::count)> bombMeshes_;
    std::array<BombType, AircraftLayout::maxPylons> pylonLoads_{};
    std::vector<AircraftBomb> fallingBombs_;
    BombType bombSelection_ = BombType::light;
    entt::entity cube_ = entt::null;
};
