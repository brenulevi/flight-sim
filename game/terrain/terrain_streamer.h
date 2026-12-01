#pragma once

#include <array>
#include <condition_variable>
#include <deque>
#include <exception>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <set>
#include <span>
#include <thread>

#include "rendering/mesh.h"
#include "rendering/render_queue.h"
#include "terrain.h"
#include "terrain_lod.h"

class Material;

struct TerrainStreamingStats
{
    std::array<std::size_t, TerrainLod::maxLevel + 1> tilesByLevel{};
    std::size_t residentTiles = 0;
    std::size_t pendingTiles = 0;
    std::size_t triangles = 0;
};

class TerrainStreamer
{
public:
    static constexpr int viewRadius = TerrainLod::viewRadius;
    static constexpr float viewDistance = Terrain::chunkSize * viewRadius;

    explicit TerrainStreamer(const Terrain& terrain);
    // All public methods run on the render thread. CPU mesh generation runs on a worker.
    bool update(ChunkCoord center);
    // Gameplay uses deferred CPU rebuilds; tools may request an immediate visible edit.
    void refresh(std::span<const ChunkCoord> affected, bool immediate = true);
    void submit(RenderQueue& queue, const Material& material, bool wireframe = false) const;
    TerrainStreamingStats stats() const;
    std::span<const TerrainTile> visibleTiles() const { return selected_; }

private:
    struct UploadedTile
    {
        explicit UploadedTile(const TerrainChunk& data, std::uint64_t frame);
        Mesh mesh;
        glm::vec3 minimum;
        glm::vec3 maximum;
        std::uint64_t revision;
        std::uint64_t lastUsed;
    };

    void requestMissing();
    void selectAndEvict();
    void buildTiles(std::stop_token stop);

    const Terrain& terrain_;
    std::map<TerrainTile, std::unique_ptr<UploadedTile>> loaded_;
    std::optional<ChunkCoord> center_;
    TerrainLod::Plan plan_;
    std::vector<TerrainTile> selected_;
    std::uint64_t frame_ = 0;

    mutable std::mutex mutex_;
    std::condition_variable_any changed_;
    std::set<TerrainTile> needed_;
    std::set<TerrainTile> pending_;
    std::optional<TerrainTile> building_;
    std::deque<TerrainTile> requests_;
    std::deque<TerrainChunk> ready_;
    std::exception_ptr workerError_;
    // Last member: stop and join before the worker's data is destroyed.
    std::jthread worker_;
};
