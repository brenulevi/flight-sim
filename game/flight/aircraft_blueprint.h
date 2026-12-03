#pragma once

#include <algorithm>
#include <filesystem>
#include <functional>
#include <optional>
#include <vector>
#include "aircraft_layout.h"
#include "voxel/voxel_grid.h"

// Fuel tanks and ammunition boxes set what a design can carry.
struct AircraftLoadoutCapacity
{
    int fuelLiters = 0;
    std::array<int, static_cast<std::size_t>(AircraftAmmo::count)> ammoRounds{};

    int maxRounds(AircraftAmmo ammo) const { return ammoRounds.at(static_cast<std::size_t>(ammo)); }
    int loadedRounds(const AircraftLoadout& loadout) const
    {
        const int capacity = maxRounds(loadout.ammo);
        return std::clamp(loadout.rounds.value_or(capacity), 0, capacity);
    }
    int loadedFuel(const AircraftLoadout& loadout) const
    {
        return std::clamp(loadout.fuelLiters.value_or(fuelLiters), 0, fuelLiters);
    }
};

// An editable aircraft design: one voxel lattice plus components.
//
// Every voxel has a block type and color (see aircraft_layout.h) and belongs to group 0
// (the fixed airframe) or to control group k (layout().controls[k - 1]). Mounts refer to
// lattice cells. Modules (engines, ammunition boxes, fuel tanks, the pilot) supply sets of
// their own fixed voxels, which voxel edits leave alone. The physical properties are
// derived from this data by AircraftAnalysis.
class AircraftBlueprint
{
public:
    static constexpr float cellSize = 0.1f;
    static constexpr glm::ivec3 size{160, 64, 160};
    static constexpr glm::vec3 origin{-8.0f, -3.0f, -8.0f};

    // A compact copy of the whole design for undo and comparisons.
    struct Snapshot
    {
        std::vector<std::uint32_t> cells;
        std::vector<std::uint16_t> values; // voxel | group << 8
        AircraftLayout layout;
        bool stock = false;
        bool operator==(const Snapshot&) const = default;
    };

    AircraftBlueprint(); // The stock airplane.
    static AircraftBlueprint blank();
    static const AircraftBlueprint& stock();
    bool isStock() const { return stock_; }

    bool inBounds(glm::ivec3 cell) const;
    glm::vec3 center(glm::ivec3 cell) const { return voxels_.center(cell); }
    glm::ivec3 cellAt(glm::vec3 point) const;
    std::uint8_t voxel(glm::ivec3 cell) const { return voxels_.get(cell); }
    std::uint8_t group(glm::ivec3 cell) const { return groups_.get(cell); }
    std::size_t count() const;
    // Inclusive bounds of the occupied cells.
    std::optional<std::pair<glm::ivec3, glm::ivec3>> bounds() const;
    void forEachVoxel(const std::function<void(glm::ivec3 cell, std::uint8_t voxel, std::uint8_t group)>& visit) const;
    std::optional<VoxelHit> trace(glm::vec3 start, glm::vec3 end) const;

    // A zero voxel erases the cell and any mount on it. Module cells and module block types
    // are refused. Returns whether anything changed.
    bool setVoxel(glm::ivec3 cell, std::uint8_t voxel, std::uint8_t group = 0);
    bool setGroup(glm::ivec3 cell, std::uint8_t group);

    // Part 0 is the fixed airframe and part k is control group k - 1. Grids are cropped to
    // their voxels and share the lattice spacing; an empty part has an empty 1-cell grid.
    std::size_t partCount() const { return 1 + layout_.controls.size(); }
    VoxelGrid part(std::size_t index) const;

    const AircraftLayout& layout() const { return layout_; }
    void setLoadout(const AircraftLoadout& loadout);
    AircraftLoadoutCapacity loadoutCapacity() const;
    // A module's box must be in bounds and its occupied cells free; there is one pilot at most.
    bool canPlace(const ModuleMount& module) const;
    bool addModule(const ModuleMount& module);
    bool removeModule(std::size_t index);
    std::optional<std::size_t> moduleAt(glm::ivec3 cell) const;
    // The cell at the middle of the pilot module, which anchors the airframe.
    std::optional<glm::ivec3> seat() const;
    std::optional<std::size_t> addControl(std::string name = {});
    bool removeControl(std::size_t index); // Its voxels return to the airframe.
    ControlGroup& control(std::size_t index);
    bool addPropeller(const PropellerMount& propeller);
    bool removePropeller(std::size_t index);
    PropellerMount& propeller(std::size_t index);
    bool addWheel(const WheelMount& wheel);
    bool removeWheel(std::size_t index);
    WheelMount& wheel(std::size_t index);
    std::optional<glm::vec3> wheelHub(std::size_t index) const;
    bool canAddPylon(glm::ivec3 cell) const;
    bool addPylon(const PylonMount& pylon);
    bool removePylon(std::size_t index);
    bool setPylonBomb(std::size_t index, BombType bomb);
    // Mounts must sit on fixed airframe voxels.
    bool mountable(glm::ivec3 cell) const;
    // A mount between two mirrored centerline voxels sits on the symmetry plane.
    glm::vec3 mountPosition(glm::ivec3 cell) const;

    Snapshot snapshot() const;
    void restore(const Snapshot& snapshot);

    void save(const std::filesystem::path& path) const;
    // Reads the current format and every earlier MINEFLIGHT format.
    static AircraftBlueprint load(const std::filesystem::path& path);

private:
    struct Empty {};
    explicit AircraftBlueprint(Empty);
    void include(glm::ivec3 cell);
    void dropMounts(glm::ivec3 cell);
    void fillModule(const ModuleMount& module, bool place);
    static AircraftBlueprint fromParts(const std::array<VoxelGrid, 7>& parts);
    static AircraftBlueprint loadLegacy(std::istream& file, const std::string& header);

    VoxelGrid voxels_;
    VoxelGrid groups_;
    AircraftLayout layout_;
    glm::ivec3 low_{size};
    glm::ivec3 high_{-1};
    bool stock_ = false;
};
