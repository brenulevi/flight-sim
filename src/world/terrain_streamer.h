#pragma once

#include <condition_variable>
#include <deque>
#include <exception>
#include <map>
#include <mutex>
#include <optional>
#include <span>
#include <thread>

#include <glm/mat4x4.hpp>

#include "rendering/mesh.h"
#include "terrain.h"

class Renderer;

class TerrainStreamer
{
public:
    static constexpr int viewRadius = 10;

    explicit TerrainStreamer(const Terrain& terrain);
    // Returns true when the set of drawable chunks changes.
    bool update(ChunkCoord center);
    void refresh(std::span<const ChunkCoord> affected);
    void drawVisible(const Renderer& renderer, const glm::mat4& viewProjection) const;

private:
    struct UploadedChunk
    {
        explicit UploadedChunk(const TerrainChunk& data);

        Mesh mesh;
        glm::vec3 minimum;
        glm::vec3 maximum;
    };

    void moveCenter(ChunkCoord center);
    void buildChunks(std::stop_token stop);

    const Terrain& terrain_;
    std::map<ChunkCoord, UploadedChunk> loaded_;

    std::mutex mutex_;
    std::condition_variable_any changed_;
    std::optional<ChunkCoord> center_;
    std::optional<ChunkCoord> building_;
    std::deque<ChunkCoord> requests_;
    std::deque<TerrainChunk> ready_;
    std::exception_ptr workerError_;
    std::jthread worker_;
};
