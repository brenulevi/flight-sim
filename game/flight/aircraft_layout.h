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
// nibble. Zero is air; color zero is never used for a solid voxel.
enum class BlockType : std::uint8_t { frame, wing, stabilizer, engine, ballast, canopy, count };

struct BlockInfo
{
    std::string_view name;
    float mass;        // kg per 10 cm voxel.
    float crushForce;  // N per 10 cm column while plastically crushed.
    bool lifting;      // Contributes a lifting surface.
    bool cambered;     // Produces lift at zero angle of attack.
};

inline constexpr std::array<BlockInfo, static_cast<std::size_t>(BlockType::count)> blockInfo{{
    {"FRAME", 0.128f, 1800.0f, false, false},
    {"WING", 0.07f, 900.0f, true, true},
    {"STABILIZER", 0.07f, 900.0f, true, false},
    {"ENGINE", 0.22f, 4000.0f, false, false},
    {"BALLAST", 1.0f, 3000.0f, false, false},
    {"CANOPY", 0.05f, 1000.0f, false, false},
}};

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
constexpr bool validVoxel(std::uint8_t voxel)
{
    return voxel == 0 || ((voxel >> 4) < static_cast<int>(BlockType::count) &&
                          voxelColor(voxel) >= 1 && voxelColor(voxel) <= paintColorCount);
}

struct AircraftAttachment
{
    std::size_t part = 0;
    glm::ivec3 cell{0};
};

enum class EngineKind : std::uint8_t { propeller, jet };
enum class ControlAxis : std::uint8_t { pitch, roll, yaw };
enum class AircraftAmmo : std::uint8_t { standard, light, heavy, count };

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

struct EngineMount
{
    glm::ivec3 cell{0};
    glm::vec3 normal{0, 0, -1};   // Face of the mount voxel the engine sits on.
    glm::vec3 direction{0, 0, -1}; // Thrust direction, aircraft-local.
    EngineKind kind = EngineKind::propeller;
    glm::quat rotation = neutralPartRotation; // Tilt around the face mount in aircraft coordinates.
    bool operator==(const EngineMount&) const = default;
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
    static constexpr std::size_t maxEngines = 4;
    static constexpr std::size_t maxWheels = 8;
    std::optional<glm::ivec3> seat;
    std::vector<ControlGroup> controls;
    std::vector<EngineMount> engines;
    std::vector<WheelMount> wheels;
    AircraftLoadout loadout;
    bool operator==(const AircraftLayout&) const = default;
};
