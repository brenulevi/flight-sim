#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <map>
#include <set>
#include <stdexcept>

#include <glm/geometric.hpp>

#include "terrain/terrain.h"
#include "terrain/terrain_lod.h"

namespace
{
    void require(bool value, const char* message) { if (!value) throw std::runtime_error(message); }

    std::map<ChunkCoord, int> coverage(const auto& tiles)
    {
        std::map<ChunkCoord, int> cells;
        for (const auto tile : tiles)
            for (int z = tile.origin.z; z < tile.origin.z + tile.span(); ++z)
                for (int x = tile.origin.x; x < tile.origin.x + tile.span(); ++x)
                    require(cells.emplace(ChunkCoord{x,z}, tile.level).second, "Terrain tiles overlap");
        return cells;
    }

    void plansAndTransitions()
    {
        for (const ChunkCoord center : {ChunkCoord{0,0}, {-1,-1}, {-17,31}, {42,-73}})
        {
            const auto plan = TerrainLod::plan(center);
            const auto cells = coverage(plan.leaves);
            require(cells.size() == plan.roots.size() * (1 << (2 * TerrainLod::maxLevel)), "Plan has uncovered cells");
            require(plan.leaves.size() < 1000, "Distant terrain still requires thousands of draw calls");
            for (int z = -TerrainLod::viewRadius; z <= TerrainLod::viewRadius; ++z)
                for (int x = -TerrainLod::viewRadius; x <= TerrainLod::viewRadius; ++x)
                {
                    const auto level = cells.at({center.x + x,center.z + z});
                    if (std::max(std::abs(x),std::abs(z)) <= TerrainLod::detailRadius)
                        require(level == 0, "Nearby terrain lost full detail");
                    if (std::max(std::abs(x),std::abs(z)) > 50)
                        require(level >= 3, "Distant terrain did not use aggressive LOD");
                }
            for (const auto tile : plan.nodes)
            {
                require(tile.origin.x % tile.span() == 0 && tile.origin.z % tile.span() == 0, "Tile alignment failed at negative coordinates");
                if (tile.level > 0)
                    for (const auto child : terrainChildren(tile)) require(terrainParent(child) == tile, "Quadtree parent disagrees with child");
            }
            const auto selected = TerrainLod::select(plan,plan.nodes);
            require(std::set<TerrainTile>(selected.begin(),selected.end()) == plan.leaves, "Fully loaded selection disagrees with desired LOD");
            for (const auto& [coord, level] : cells)
            {
                for (const auto neighbor : {ChunkCoord{coord.x + 1,coord.z}, ChunkCoord{coord.x,coord.z + 1}})
                    if (const auto entry = cells.find(neighbor); entry != cells.end())
                        require(std::abs(level - entry->second) <= 1, "Adjacent LOD tiles differ by more than one level");
            }
        }
        const TerrainTile parent{{-2,0},1};
        const auto children = terrainChildren(parent);
        TerrainLod::Plan refine;
        refine.roots = {parent};
        refine.nodes.insert(parent);
        refine.nodes.insert(children.begin(),children.end());
        refine.leaves.insert(children.begin(),children.end());
        std::set<TerrainTile> resident{parent};
        for (int i = 0; i < 3; ++i)
        {
            resident.insert(children[i]);
            require(TerrainLod::select(refine,resident) == std::vector<TerrainTile>{parent}, "Parent disappeared before child coverage was complete");
        }
        resident.insert(children.back());
        require(TerrainLod::select(refine,resident).size() == 4, "Complete children did not replace parent");
        TerrainLod::Plan coarsen{{parent},{parent},{parent}};
        resident.erase(parent);
        require(TerrainLod::select(coarsen,resident).size() == 4, "Coarsening dropped old child coverage");
        resident.insert(parent);
        require(TerrainLod::select(coarsen,resident) == std::vector<TerrainTile>{parent}, "Coarsening retained overlapping children");

        // A camera move must preserve all previously covered cells in the shared horizon,
        // even while both refinement and coarsening replacements are still queued.
        const auto before = TerrainLod::plan({-1,0}), after = TerrainLod::plan({1,1});
        const auto oldCoverage = coverage(before.leaves), newCoverage = coverage(after.leaves);
        const auto during = coverage(TerrainLod::select(after,before.nodes));
        for (const auto& [coord,level] : newCoverage)
            if (oldCoverage.contains(coord)) require(during.contains(coord), "Camera movement opened a hole during LOD transition");
    }

    void meshesAndEdits()
    {
        Terrain terrain(42617u);
        const auto full = terrain.buildChunk({-1,0}), tile = terrain.buildTile({{-1,0},0});
        require(full.indices == tile.indices && full.vertices.size() == tile.vertices.size(), "LOD changed physics mesh topology");
        for (std::size_t i = 0; i < full.vertices.size(); ++i)
            require(full.vertices[i].position == tile.vertices[i].position && full.vertices[i].color == tile.vertices[i].color,
                    "LOD zero no longer matches the stepped terrain");
        for (int level = 1; level <= TerrainLod::maxLevel; ++level)
        {
            const TerrainTile key{{0,0},level};
            const auto mesh = terrain.buildTile(key);
            const int step = key.sampleStep();
            const int cells = Terrain::cellsPerChunk * key.span() / step;
            const auto fullMinimum = static_cast<std::size_t>(key.span() * key.span() * Terrain::cellsPerChunk * Terrain::cellsPerChunk * 6);
            require(mesh.indices.size() < fullMinimum, "Distant columns do not reduce geometry");
            require(mesh.indices.size() <= static_cast<std::size_t>((3*cells*cells + 4*cells) * 6),
                    "Coarse columns contain redundant interior faces");
            require(mesh.vertices.size() % 4 == 0 && mesh.indices.size() == mesh.vertices.size() / 4 * 6,
                    "Block LOD contains incomplete faces");
            std::set<std::pair<int,int>> tops;
            bool verticalFace = false;
            for (std::size_t i = 0; i < mesh.vertices.size(); i += 4)
            {
                const auto& first = mesh.vertices[i];
                const auto n = first.normal;
                require(std::abs(n.x) + std::abs(n.y) + std::abs(n.z) == 1 &&
                        (std::abs(n.x) == 1 || std::abs(n.y) == 1 || std::abs(n.z) == 1),
                        "Distant mountains lost their axis-aligned block faces");
                for (int j = 0; j < 4; ++j)
                {
                    const auto& vertex = mesh.vertices[i+j];
                    const auto p = vertex.position;
                    require(std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z), "LOD mesh has nonfinite positions");
                    require(vertex.normal == n && vertex.color == first.color, "Block LOD uses smoothed shading");
                    require(glm::dot(p-first.position,n) == 0, "LOD face is sloped instead of flat");
                    require(p.x >= mesh.minimum.x && p.y >= mesh.minimum.y && p.z >= mesh.minimum.z &&
                            p.x <= mesh.maximum.x && p.y <= mesh.maximum.y && p.z <= mesh.maximum.z, "LOD bounds exclude vertices");
                }
                require(glm::dot(glm::cross(mesh.vertices[i+1].position-first.position,
                                           mesh.vertices[i+2].position-first.position),n) > 0,
                        "Block LOD triangle winding disagrees with its normal");
                if (n.y == 1)
                {
                    const auto p = first.position;
                    const auto width = static_cast<float>(step * Terrain::cellSize);
                    require(mesh.vertices[i+2].position == p + glm::vec3{width,0,width}, "Coarse top is not a square column");
                    require(p.y == terrain.heightAt(p.x + width/2,p.z + width/2), "Coarse column does not represent its sampled terrain");
                    require(tops.insert({static_cast<int>(p.x),static_cast<int>(p.z)}).second, "Duplicate column tops");
                }
                else verticalFace = true;
            }
            require(tops.size() == static_cast<std::size_t>(cells*cells), "Coarse mesh has gaps between columns");
            require(verticalFace, "Distant mountains are missing vertical block sides");
            for (const auto index : mesh.indices) require(index < mesh.vertices.size(), "LOD index is out of range");
            require(mesh.minimum.y <= -128, "Missing crack-hiding boundary walls");
        }
        const TerrainTile coarse{{0,0},4};
        auto revision = terrain.tileRevision(coarse);
        for (const auto point : {glm::vec3{128,0,128}, {144,0,128}, {160,0,128}, {384,0,384}})
        {
            terrain.carveCrater({point.x,terrain.heightAt(point.x,point.z),point.z},{0,1,0},{0,-70,0});
            const auto next = terrain.tileRevision(coarse);
            require(next > revision, "Coarse revision missed an edit in a different constituent chunk");
            revision = next;
        }
        require(terrain.buildTile(coarse).revision == revision, "Built tile revision does not match edited terrain");
        terrain.carveCrater({-64,terrain.heightAt(-64,128),128},{0,1,0},{0,-70,0});
        require(terrain.tileRevision(coarse) > revision, "Coarse normal halo was not invalidated by a neighboring edit");
        revision = terrain.tileRevision(coarse);
        terrain.carveCrater({10000,terrain.heightAt(10000,10000),10000},{0,1,0},{0,-70,0});
        require(terrain.tileRevision(coarse) == revision, "Unrelated crater invalidated a distant tile");
        bool invalid = false;
        try { terrain.buildTile({{1,0},2}); } catch (const std::invalid_argument&) { invalid = true; }
        require(invalid, "Unaligned coarse tile was accepted");
    }
}

int main()
{
    try
    {
        plansAndTransitions();
        meshesAndEdits();
        const auto plan = TerrainLod::plan({0,0});
        std::cout << "LOD coverage, transitions, meshes, shared edges, and edits passed (" << plan.leaves.size()
                  << " tiles across " << plan.roots.size() * 256 << " full-size chunk footprints)\n";
        return EXIT_SUCCESS;
    }
    catch (const std::exception& error) { std::cerr << error.what() << '\n'; return EXIT_FAILURE; }
}
