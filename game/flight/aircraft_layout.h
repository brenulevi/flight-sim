#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <string_view>
#include <vector>
#include <glm/gtc/quaternion.hpp>
#include <glm/vec3.hpp>

// A voxel byte stores its block type in the high nibble and its paint color in the low
// nibble. Zero is air. Engine voxels use the low nibble for the prefab and its finish.
// Engine, ammunition, fuel and pilot voxels belong to modules (see ModuleModel): the
// workshop places them as whole prefabs and brushes cannot paint or erase them.
enum class BlockType : std::uint8_t { frame, wing, stabilizer, engine, ballast, canopy, ammo, fuel, pilot, count };

struct BlockInfo
{
    std::string_view name;
    float mass;        // kg per 10 cm voxel.
    float crushForce;  // N per 10 cm column while plastically crushed.
    bool lifting;      // Contributes a lifting surface.
    bool cambered;     // Produces lift at zero angle of attack.
    bool module;       // Only modules place this block.
};

inline constexpr std::array<BlockInfo, static_cast<std::size_t>(BlockType::count)> blockInfo{{
    {"FRAME", 0.128f, 1800.0f, false, false, false},
    {"WING", 0.07f, 900.0f, true, true, false},
    {"STABILIZER", 0.07f, 900.0f, true, false, false},
    {"ENGINE", 0.32f, 4000.0f, false, false, true},
    {"BALLAST", 1.0f, 3000.0f, false, false, false},
    {"CANOPY", 0.05f, 1000.0f, false, false, false},
    {"AMMO", 0.12f, 1500.0f, false, false, true},
    {"FUEL", 0.05f, 900.0f, false, false, true},
    {"PILOT", 0.5f, 900.0f, false, false, true},
}};
constexpr bool moduleBlock(BlockType type) { return blockInfo[static_cast<std::size_t>(type)].module; }

inline constexpr std::uint8_t paintColorCount = 12;

constexpr std::uint8_t encodeVoxel(BlockType type, std::uint8_t color)
{
    return static_cast<std::uint8_t>((static_cast<std::uint8_t>(type) << 4) | (color & 0x0f));
}
constexpr BlockType voxelBlock(std::uint8_t voxel)
{
    const auto type = static_cast<std::uint8_t>(voxel >> 4);
    return type < static_cast<std::uint8_t>(BlockType::count) ? static_cast<BlockType>(type) : BlockType::frame;
}
constexpr std::uint8_t voxelColor(std::uint8_t voxel) { return voxel & 0x0f; }
constexpr const BlockInfo& voxelInfo(std::uint8_t voxel) { return blockInfo[static_cast<std::size_t>(voxelBlock(voxel))]; }
constexpr bool moduleVoxel(std::uint8_t voxel) { return voxel != 0 && voxelInfo(voxel).module; }
constexpr bool validVoxel(std::uint8_t voxel)
{
    return voxel == 0 || voxelBlock(voxel) == BlockType::engine || ((voxel >> 4) < static_cast<int>(BlockType::count) &&
                          voxelColor(voxel) >= 1 && voxelColor(voxel) <= paintColorCount);
}
float voxelMass(std::uint8_t voxel);
std::uint8_t voxelPaint(std::uint8_t voxel);

struct AircraftAttachment
{
    std::size_t part = 0;
    glm::ivec3 cell{0};
};

enum class ControlAxis : std::uint8_t { pitch, roll, yaw };
enum class AircraftAmmo : std::uint8_t { standard, light, heavy, count };
enum class BombType : std::uint8_t { empty, light, medium, heavy, count };

struct PylonMount
{
    glm::ivec3 cell{0};
    BombType bomb = BombType::light;
    bool operator==(const PylonMount&) const = default;
};

inline constexpr glm::quat neutralPartRotation{1, 0, 0, 0};

struct AircraftLoadout
{
    AircraftAmmo ammo = AircraftAmmo::standard;
    std::optional<int> rounds;     // Unset fills the available storage.
    std::optional<int> fuelLiters;
    bool operator==(const AircraftLoadout&) const = default;
};

// A set of voxels that rotates about a hinge. The pilot's pitch, roll and yaw commands
// move it according to the assigned axes; the analysis finds the deflection direction
// that produces each assigned moment, so mirrored ailerons need no manual sign.
struct ControlGroup
{
    std::string name;
    std::array<bool, 3> axes{};
    bool inverted = false;
    float maxDeflection = 0.45f; // radians
    // Without a manual hinge the analysis fits one along the boundary with the frame.
    std::optional<std::array<glm::vec3, 2>> hinge;
    glm::quat rotation = neutralPartRotation; // Neutral pose around the hinge pivot.
    bool operator==(const ControlGroup&) const = default;
};

// The engines' combined power is shared by every propeller still attached to the airframe.
struct PropellerMount
{
    glm::ivec3 cell{0};
    glm::vec3 normal{0, 0, -1};   // Face of the mount voxel the propeller sits on.
    glm::vec3 direction{0, 0, -1}; // Thrust direction, aircraft-local.
    glm::quat rotation = neutralPartRotation; // Tilt around the face mount in aircraft coordinates.
    bool operator==(const PropellerMount&) const = default;
};

enum class ModuleKind : std::uint8_t { engine, ammo, fuel, pilot, count };
enum class EngineShape : std::uint8_t { flat4, inline6, radial9, v12 };

// A prefab of module voxels. Size is in cells with the length along Z; widths and
// lengths are even so a module can sit centered on the symmetry plane. Value is the engine
// power (W), the ammunition capacity (standard rounds) or the fuel volume (liters).
struct ModuleModel
{
    std::string_view name;
    ModuleKind kind;
    glm::ivec3 size;
    float value;
    std::uint8_t color; // Paint index of its voxels.
    std::optional<EngineShape> engineShape;
};

inline constexpr std::array moduleModels{
    ModuleModel{"FLAT 4", ModuleKind::engine, {6, 4, 8}, 90000.0f, 11, EngineShape::flat4},
    ModuleModel{"INLINE 6", ModuleKind::engine, {6, 6, 12}, 160000.0f, 11, EngineShape::inline6},
    ModuleModel{"RADIAL 9", ModuleKind::engine, {10, 10, 6}, 225000.0f, 11, EngineShape::radial9},
    ModuleModel{"V12", ModuleKind::engine, {8, 8, 16}, 400000.0f, 11, EngineShape::v12},
    ModuleModel{"AMMO S", ModuleKind::ammo, {4, 3, 4}, 300.0f, 9, {}},
    ModuleModel{"AMMO M", ModuleKind::ammo, {4, 4, 6}, 600.0f, 9, {}},
    ModuleModel{"AMMO L", ModuleKind::ammo, {6, 5, 8}, 1200.0f, 9, {}},
    ModuleModel{"TANK S", ModuleKind::fuel, {4, 3, 4}, 40.0f, 7, {}},
    ModuleModel{"TANK M", ModuleKind::fuel, {4, 4, 6}, 85.0f, 7, {}},
    ModuleModel{"TANK L", ModuleKind::fuel, {6, 5, 8}, 210.0f, 7, {}},
    ModuleModel{"PILOT", ModuleKind::pilot, {4, 8, 5}, 0.0f, 10, {}},
};

constexpr BlockType moduleBlockType(ModuleKind kind)
{
    constexpr std::array types{BlockType::engine, BlockType::ammo, BlockType::fuel, BlockType::pilot};
    return types[static_cast<std::size_t>(kind)];
}

// Orientation: which aircraft axis the model's length (Z) runs along, 0 = Z, 1 = X, 2 = Y.
struct ModuleMount
{
    std::uint8_t model = 0;
    glm::ivec3 cell{0}; // Lowest corner.
    std::uint8_t orientation = 0;
    bool solidEngine = false; // Preserves the occupied cells and mounts of pre-shape designs.
    const ModuleModel& info() const { return moduleModels.at(model); }
    ModuleKind kind() const { return info().kind; }
    glm::ivec3 size() const
    {
        const auto s = info().size;
        return orientation == 1 ? glm::ivec3{s.z, s.y, s.x} : orientation == 2 ? glm::ivec3{s.x, s.z, s.y} : s;
    }
    // The offset is relative to the mount's lowest corner in its installed orientation.
    std::uint8_t voxel(glm::ivec3 offset) const;
    bool contains(glm::ivec3 point) const { return voxel(point - cell) != 0; }
    template <class Visit>
    void forEachVoxel(Visit&& visit) const
    {
        const auto extent = size();
        for (int z = 0; z < extent.z; ++z)
            for (int y = 0; y < extent.y; ++y)
                for (int x = 0; x < extent.x; ++x)
                {
                    const glm::ivec3 offset{x, y, z};
                    if (const auto value = voxel(offset)) visit(cell + offset, value);
                }
    }
    bool operator==(const ModuleMount&) const = default;
};

struct WheelMount
{
    glm::ivec3 cell{0};
    float strut = 0.95f; // Hub distance below the mount voxel center.
    bool steerable = false;
    bool brakes = true;
    glm::quat rotation = neutralPartRotation; // Strut and wheel orientation around the mount.
    bool operator==(const WheelMount&) const = default;
};

// Components refer to lattice cells of the blueprint (see AircraftBlueprint).
struct AircraftLayout
{
    static constexpr std::size_t maxControls = 8;
    static constexpr std::size_t maxPropellers = 8;
    static constexpr std::size_t maxWheels = 8;
    static constexpr std::size_t maxPylons = 8;
    static constexpr std::size_t maxModules = 32;
    static constexpr std::size_t maxTanks = 8; // Each tank has a leak and a fire bit.
    static constexpr std::size_t maxAmmoBoxes = 8; // Each box has a detonation bit.
    std::vector<ControlGroup> controls;
    std::vector<PropellerMount> propellers;
    std::vector<ModuleMount> modules;
    std::vector<WheelMount> wheels;
    std::vector<PylonMount> pylons;
    AircraftLoadout loadout;
    std::optional<std::size_t> pilot() const
    {
        for (std::size_t i = 0; i < modules.size(); ++i)
            if (modules[i].kind() == ModuleKind::pilot) return i;
        return std::nullopt;
    }
    std::size_t moduleCount(ModuleKind kind) const
    {
        std::size_t total = 0;
        for (const auto& module : modules) total += module.kind() == kind;
        return total;
    }
    bool operator==(const AircraftLayout&) const = default;
};
