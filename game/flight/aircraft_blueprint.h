#pragma once

#include <array>
#include <filesystem>
#include "aircraft_layout.h"
#include "voxel/voxel_grid.h"

class AircraftBlueprint
{
public:
    AircraftBlueprint();

    static const std::array<VoxelGrid, AircraftLayout::partCount>& stockParts();
    const VoxelGrid& part(std::size_t index) const { return parts_.at(index); }
    const VoxelGrid& wing(std::size_t side) const { return part(side + 1); }
    const AircraftLayout& layout() const { return layout_; }
    glm::ivec3 cellAt(std::size_t part, glm::vec3 position) const;
    glm::vec3 mountPoint(AircraftAttachment attachment) const;
    bool canSetPartVoxel(std::size_t part, glm::ivec3 cell, std::uint8_t material) const;
    bool setPartVoxel(std::size_t part, glm::ivec3 cell, std::uint8_t material);
    bool moveVoxel(AircraftAttachment source, std::size_t destination);
    bool setSeat(AircraftAttachment attachment);
    bool setEngine(AircraftAttachment attachment, glm::vec3 direction);
    bool setGear(std::size_t wheel, AircraftAttachment attachment);
    bool toggleGearSteering(std::size_t wheel);
    bool setHinge(std::size_t control, ControlHinge hinge);
    bool reverseHinge(std::size_t control);
    bool flightReady() const;
    void save(const std::filesystem::path& path) const;
    static AircraftBlueprint load(const std::filesystem::path& path);

private:
    bool inBounds(AircraftAttachment attachment) const;
    bool canPlace(std::size_t part, glm::ivec3 cell, std::optional<std::size_t> ignoredPart) const;
    std::array<VoxelGrid, AircraftLayout::partCount> parts_;
    AircraftLayout layout_;
};
