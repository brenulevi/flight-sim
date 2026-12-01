#include "terrain_streamer.h"

#include <algorithm>
#include <cstddef>
#include <span>

#include "frame_trace.h"
#include "rendering/vertex_buffer_layout.h"

namespace
{
    constexpr std::size_t readyCapacity = 32;
    constexpr std::size_t uploadsPerFrame = 12;
    constexpr std::size_t uploadBytesPerFrame = 2 * 1024 * 1024;
    TerrainTile key(const TerrainChunk& data) { return {data.coord, data.lod}; }
}

TerrainStreamer::UploadedTile::UploadedTile(const TerrainChunk& data, std::uint64_t frame)
    : mesh(std::as_bytes(std::span(data.vertices)), data.indices, VertexBufferLayout(sizeof(ColoredVertex), {
          {0, 3, GL_FLOAT, GL_FALSE, offsetof(ColoredVertex, position)},
          {1, 3, GL_FLOAT, GL_FALSE, offsetof(ColoredVertex, normal)},
          {2, 3, GL_FLOAT, GL_FALSE, offsetof(ColoredVertex, color)},
      })), minimum(data.minimum), maximum(data.maximum), revision(data.revision), lastUsed(frame)
{
}

TerrainStreamer::TerrainStreamer(const Terrain& terrain)
    : terrain_(terrain), worker_([this](std::stop_token stop) { buildTiles(stop); })
{
}

void TerrainStreamer::requestMissing()
{
    {
        std::lock_guard lock(mutex_);
        needed_ = plan_.nodes;
        std::erase_if(ready_, [this](const auto& data) { return !needed_.contains(key(data)); });
        // Preserve in-flight and completed work when the camera moves; replace queued priorities.
        requests_.clear();
        pending_.clear();
        if (building_) pending_.insert(*building_);
        for (const auto& data : ready_) pending_.insert(key(data));
        for (const auto tile : needed_)
        {
            const auto entry = loaded_.find(tile);
            if ((entry == loaded_.end() || entry->second->revision != terrain_.tileRevision(tile)) &&
                pending_.insert(tile).second) requests_.push_back(tile);
        }
        std::ranges::sort(requests_, [center = *center_](TerrainTile a, TerrainTile b) {
            // Establish coarse coverage first, then progressively refine it from the camera out.
            if (a.level != b.level) return a.level > b.level;
            return TerrainLod::distance(a, center) < TerrainLod::distance(b, center);
        });
    }
    changed_.notify_one();
}

void TerrainStreamer::buildTiles(std::stop_token stop)
{
    try
    {
        std::unique_lock lock(mutex_);
        while (changed_.wait(lock, stop, [this] { return !requests_.empty() && ready_.size() < readyCapacity; }) &&
               !stop.stop_requested())
        {
            const TerrainTile tile = requests_.front();
            requests_.pop_front();
            building_ = tile;
            lock.unlock();
            auto data = terrain_.buildTile(tile);
            lock.lock();
            building_.reset();
            if (needed_.contains(tile)) ready_.push_back(std::move(data));
            else pending_.erase(tile);
        }
    }
    catch (...)
    {
        std::lock_guard lock(mutex_);
        workerError_ = std::current_exception();
    }
}

void TerrainStreamer::selectAndEvict()
{
    std::set<TerrainTile> resident;
    for (const auto& [tile, data] : loaded_) resident.insert(tile);
    selected_ = TerrainLod::select(plan_, resident);
    std::set<TerrainTile> pinned = plan_.nodes;
    for (const auto tile : selected_)
    {
        pinned.insert(tile);
        loaded_.at(tile)->lastUsed = frame_;
    }
    // A bounded spare cache lets both refinement and coarsening reuse the previous coverage.
    const auto budget = std::max<std::size_t>(256, plan_.leaves.size() * 2);
    std::vector<TerrainTile> spare;
    for (auto entry = loaded_.begin(); entry != loaded_.end();)
    {
        if (!pinned.contains(entry->first))
        {
            if (TerrainLod::distance(entry->first, *center_) > viewRadius + (1 << TerrainLod::maxLevel))
            {
                entry = loaded_.erase(entry);
                continue;
            }
            spare.push_back(entry->first);
        }
        ++entry;
    }
    std::ranges::sort(spare, [this](auto a, auto b) { return loaded_.at(a)->lastUsed < loaded_.at(b)->lastUsed; });
    for (const auto tile : spare)
    {
        if (loaded_.size() <= budget) break;
        loaded_.erase(tile);
    }
}

bool TerrainStreamer::update(ChunkCoord center)
{
    FrameTrace::Scope timing(FrameTrace::TerrainStreaming);
    ++frame_;
    const bool centerMoved = center_ != center;
    if (centerMoved)
    {
        center_ = center;
        plan_ = TerrainLod::plan(center);
        requestMissing();
    }
    std::vector<TerrainChunk> batch;
    {
        std::lock_guard lock(mutex_);
        if (workerError_) std::rethrow_exception(workerError_);
        std::size_t bytes = 0;
        while (!ready_.empty() && batch.size() < uploadsPerFrame)
        {
            const auto& data = ready_.front();
            const auto size = data.vertices.size() * sizeof(ColoredVertex) + data.indices.size() * sizeof(unsigned int);
            if (!batch.empty() && bytes + size > uploadBytesPerFrame) break;
            bytes += size;
            pending_.erase(key(data));
            batch.push_back(std::move(ready_.front()));
            ready_.pop_front();
        }
    }
    changed_.notify_one();
    bool retry = false;
    bool uploaded = false;
    for (const auto& data : batch)
    {
        const auto tile = key(data);
        if (data.revision != terrain_.tileRevision(tile))
        {
            // Craters can invalidate in-flight builds. Retry off-thread and retain the old mesh.
            retry = true;
            continue;
        }
        loaded_.insert_or_assign(tile, std::make_unique<UploadedTile>(data, frame_));
        uploaded = true;
    }
    if (retry) requestMissing();
    if (centerMoved || uploaded) selectAndEvict();
    return centerMoved || uploaded;
}

void TerrainStreamer::refresh(std::span<const ChunkCoord> affected, bool immediate)
{
    FrameTrace::Scope timing(FrameTrace::TerrainStreaming);
    if (affected.empty() || !center_) return;
    for (auto& [tile, data] : loaded_)
    {
        if (!std::ranges::any_of(affected, [tile](auto coord) { return Terrain::affectedBy(tile, coord); })) continue;
        // Keep immediate crash feedback on detailed terrain; distant edits rebuild in the worker.
        if (immediate && tile.level == 0) data = std::make_unique<UploadedTile>(terrain_.buildChunk(tile.origin), frame_);
    }
    requestMissing();
}

void TerrainStreamer::submit(RenderQueue& queue, const Material& material, bool wireframe) const
{
    for (const auto tile : selected_)
    {
        const auto& data = *loaded_.at(tile);
        RenderItem item{data.mesh, material, glm::mat4{1}, tile.level <= 1, RenderBounds{data.minimum, data.maximum}};
        if (wireframe)
            item.wireframe = WireframeStyle{static_cast<float>(Terrain::chunkSize * tile.span()),
                                           {0.11f, 0.19f, 0.12f}, {0.97f, 0.71f, 0.25f}};
        queue.push_back(item);
    }
}

TerrainStreamingStats TerrainStreamer::stats() const
{
    TerrainStreamingStats result;
    result.residentTiles = loaded_.size();
    for (const auto tile : selected_)
    {
        ++result.tilesByLevel[tile.level];
        result.triangles += loaded_.at(tile)->mesh.indexCount() / 3;
    }
    std::lock_guard lock(mutex_);
    result.pendingTiles = pending_.size();
    return result;
}
