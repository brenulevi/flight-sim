#include "aircraft_blueprint.h"

#include <algorithm>
#include <stdexcept>

#include <glm/common.hpp>

#include "rendering/obj_geometry.h"

namespace
{
    constexpr std::uint8_t aluminum = 11;
    constexpr std::uint8_t steel = 5;
    constexpr std::uint8_t darkSteel = 3;
    constexpr std::uint8_t copper = 7;
    constexpr std::uint8_t solidEnginePaint = 11; // The unused copper slot for the radial.
    constexpr std::array finishes{aluminum, steel, darkSteel, copper};

    constexpr std::array<std::string_view, 4> prefabFiles{"flat_4.obj", "inline_6.obj", "radial_9.obj", "v12.obj"};
    constexpr std::array<std::string_view, 4> finishNames{"aluminum", "steel", "dark_steel", "copper"};

    VoxelGrid loadEnginePrefab(const ModuleModel& model)
    {
        const auto shape = static_cast<std::size_t>(*model.engineShape);
        const auto path = std::filesystem::path(MINE_FLIGHT_ENGINE_PREFAB_DIR) / prefabFiles[shape];
        const auto geometry = loadObj(path);
        const auto invalid = [&] { return std::runtime_error("Invalid engine prefab " + path.string()); };

        constexpr float spacing = AircraftBlueprint::cellSize;
        const auto bounds = glm::vec3(model.size) * spacing;
        for (const auto position : geometry.positions)
            if (glm::any(glm::lessThan(position, glm::vec3{0})) ||
                glm::any(glm::greaterThan(position, bounds + 1e-5f))) throw invalid();

        std::array<VoxelMesh, finishes.size()> meshes;
        for (const auto& section : geometry.sections)
        {
            const auto found = std::ranges::find(finishNames, section.material);
            const auto finish = section.material.empty() ? 0 : static_cast<std::size_t>(found - finishNames.begin());
            if (finish == finishes.size() || 4 * shape + finish == solidEnginePaint) throw invalid();

            auto& mesh = meshes[finish];
            for (const auto& corner : section.triangles)
            {
                mesh.indices.push_back(static_cast<unsigned int>(mesh.vertices.size()));
                mesh.vertices.push_back({geometry.positions[corner.position], {}, {}});
            }
        }

        VoxelGrid result(glm::vec3{0}, model.size, spacing);
        constexpr std::array palette{glm::vec3{0}, glm::vec3{1}};
        // Voxelize each finish on its own so surfaces shared by two finishes retain their colors.
        for (std::size_t i = 0; i < meshes.size(); ++i)
        {
            const auto volume = VoxelGrid::voxelize(meshes[i], spacing, palette);
            const auto origin = glm::ivec3(glm::round(volume.origin() / spacing));
            const auto size = volume.size();
            const auto material = encodeVoxel(BlockType::engine, static_cast<std::uint8_t>(4 * shape + i));
            for (int z = 0; z < size.z; ++z)
                for (int y = 0; y < size.y; ++y)
                    for (int x = 0; x < size.x; ++x)
                    {
                        const glm::ivec3 local{x, y, z};
                        if (volume.get(local)) result.set(origin + local, material);
                    }
        }
        if (!result.count()) throw invalid();
        return result;
    }

    const std::array<VoxelGrid, prefabFiles.size()>& enginePrefabs()
    {
        static const auto prefabs = [] {
            std::array<VoxelGrid, prefabFiles.size()> grids;
            for (const auto& model : moduleModels)
                if (model.engineShape) grids[static_cast<std::size_t>(*model.engineShape)] = loadEnginePrefab(model);
            return grids;
        }();
        return prefabs;
    }
}

std::uint8_t ModuleMount::voxel(glm::ivec3 offset) const
{
    const auto extent = size();
    if (offset.x < 0 || offset.y < 0 || offset.z < 0 ||
        offset.x >= extent.x || offset.y >= extent.y || offset.z >= extent.z) return 0;
    const auto& model = info();
    if (!model.engineShape || solidEngine) return encodeVoxel(moduleBlockType(model.kind), model.color);

    const auto point = orientation == 1 ? glm::ivec3{model.size.x - 1 - offset.z, offset.y, offset.x} :
                       orientation == 2 ? glm::ivec3{offset.x, model.size.y - 1 - offset.z, offset.y} : offset;
    return enginePrefabs()[static_cast<std::size_t>(*model.engineShape)].get(point);
}

float voxelMass(std::uint8_t voxel)
{
    if (voxelBlock(voxel) != BlockType::engine || voxelColor(voxel) == solidEnginePaint) return voxelInfo(voxel).mass;
    static const auto masses = [] {
        std::array<float, 4> result{};
        for (const auto& model : moduleModels)
        {
            if (!model.engineShape) continue;
            const auto occupied = enginePrefabs()[static_cast<std::size_t>(*model.engineShape)].count();
            const auto size = model.size;
            // Keep the rated engine mass when the housing has gaps around its cylinders.
            result[static_cast<std::size_t>(*model.engineShape)] =
                size.x * size.y * size.z * blockInfo[static_cast<std::size_t>(BlockType::engine)].mass / occupied;
        }
        return result;
    }();
    return masses[voxelColor(voxel) / 4];
}

std::uint8_t voxelPaint(std::uint8_t voxel)
{
    const auto paint = voxelColor(voxel);
    if (voxelBlock(voxel) != BlockType::engine || paint == solidEnginePaint) return paint;
    return finishes[paint % 4];
}
