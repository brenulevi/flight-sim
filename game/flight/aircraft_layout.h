#pragma once

#include <array>
#include <cstddef>
#include <optional>
#include <glm/vec3.hpp>

struct AircraftAttachment
{
    std::size_t part = 0;
    glm::ivec3 cell{0};
};

struct ControlHinge
{
    AircraftAttachment first, last;
    bool reversed = false;
};

enum class EngineKind { propeller, jet };

// The stock airplane has one fuselage, two lifting surfaces and four movable
// surfaces. A blueprint stores alternate attachment points in voxel coordinates.
struct AircraftLayout
{
    static constexpr std::size_t partCount = 7;
    inline static constexpr std::array<std::size_t, 4> controlParents{1, 2, 0, 0};
    std::optional<AircraftAttachment> seat;
    std::optional<AircraftAttachment> engine;
    glm::vec3 thrustDirection{0, 0, -1};
    glm::vec3 engineMountNormal{0, 0, -1};
    EngineKind engineKind = EngineKind::propeller;
    bool useStockEquipment = true;
    std::array<std::optional<AircraftAttachment>, 3> gear{};
    unsigned int steerableGear = 1;
    std::array<std::optional<ControlHinge>, controlParents.size()> hinges{};
};
