#include <algorithm>
#include <array>
#include <chrono>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <set>
#include <stdexcept>
#include <thread>

#include <glm/ext/matrix_clip_space.hpp>
#include <glm/ext/matrix_transform.hpp>

#include "platform/window.h"
#include "rendering/colored_vertex.h"
#include "rendering/mesh.h"
#include "rendering/renderer.h"
#include "rendering/vertex_buffer_layout.h"
#include "scene/environment.h"
#include "terrain/airfield.h"
#include "world/world_assets.h"
#include "terrain/terrain_streamer.h"

namespace
{
    using Clock = std::chrono::steady_clock;
    void require(bool value, const char* message) { if (!value) throw std::runtime_error(message); }

    std::set<ChunkCoord> coverage(std::span<const TerrainTile> tiles)
    {
        std::set<ChunkCoord> result;
        for (const auto tile : tiles)
            for (int z = tile.origin.z; z < tile.origin.z + tile.span(); ++z)
                for (int x = tile.origin.x; x < tile.origin.x + tile.span(); ++x)
                    require(result.insert({x,z}).second, "Uploaded terrain contains overlapping levels");
        return result;
    }

    void settle(TerrainStreamer& streamer, ChunkCoord center)
    {
        const auto deadline = Clock::now() + std::chrono::seconds(25);
        do
        {
            streamer.update(center);
            require(glGetError() == GL_NO_ERROR, "Terrain upload produced an OpenGL error");
            if (streamer.stats().pendingTiles == 0)
            {
                const auto plan = TerrainLod::plan(center);
                const auto visible = streamer.visibleTiles();
                require(std::set<TerrainTile>(visible.begin(),visible.end()) == plan.leaves,
                        "Streaming finished without complete desired detail");
                return;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        } while (Clock::now() < deadline);
        throw std::runtime_error("Terrain streamer did not finish its background work");
    }

    void capture(const char* path, int width, int height)
    {
        std::vector<unsigned char> pixels(width * height * 3);
        glPixelStorei(GL_PACK_ALIGNMENT,1);
        glReadPixels(0,0,width,height,GL_RGB,GL_UNSIGNED_BYTE,pixels.data());
        std::ofstream output(path,std::ios::binary);
        output << "P6\n" << width << ' ' << height << "\n255\n";
        for (int y = height - 1; y >= 0; --y)
            output.write(reinterpret_cast<const char*>(pixels.data() + y * width * 3), width * 3);
    }

    void exerciseFlightShading(Renderer& renderer)
    {
        const auto sample = [] {
            std::array<unsigned char, 4> pixel;
            glReadPixels(32, 32, 1, 1, GL_RGBA, GL_UNSIGNED_BYTE, pixel.data());
            return pixel;
        };
        SceneEnvironment environment;
        environment.ambientLight = glm::vec3{1};
        environment.sky.color = {0.71f, 0.82f, 0.89f};
        environment.sky.gradient.emplace();
        environment.fog = {true, environment.sky.color, 4500, 8192, HeightFogSettings{}};
        const auto cube = createPhysicsCube(70);
        const auto material = createVertexColorMaterial();
        const auto horizonView = [](float height) {
            const glm::vec3 eye{0, height, 0};
            return RenderView{64, 64, glm::perspectiveRH_NO(glm::radians(64.0f), 1.0f, 1.0f, 2000.0f),
                              glm::lookAtRH(eye, eye + glm::vec3{0, 0, -1}, {0, 1, 0}), eye};
        };
        const auto drawCube = [&](float height) {
            const RenderQueue queue{{*cube, *material, glm::translate(glm::mat4{1}, {0, height, -1000}), false}};
            renderer.renderScene(queue, {}, environment, horizonView(height));
            return sample();
        };
        const auto low = drawCube(10);
        const auto high = drawCube(1500);
        require(low[2] > high[2] + 25, "Height fog did not decrease with altitude");
        renderer.renderScene({}, {}, environment, horizonView(10));
        const auto sky = sample();
        environment.fog.start = 350;
        environment.fog.end = 600;
        const auto far = drawCube(10);
        for (int channel = 0; channel < 3; ++channel)
            require(std::abs(far[channel] - sky[channel]) <= 2, "Distant fog did not match the sky");

        environment.fog.enabled = false;
        const auto runway = createTerrainMaterial(true);
        const auto x = Airfield::centerX;
        const auto y = Airfield::elevation;
        const auto z = Airfield::northEnd + 70.0f;
        const glm::vec3 up{0, 1, 0};
        const glm::vec3 asphalt{0.22f, 0.23f, 0.24f};
        const std::array<ColoredVertex, 4> vertices{{
            {{x - 24, y, z + 70}, up, asphalt}, {{x + 24, y, z + 70}, up, asphalt},
            {{x + 24, y, z - 70}, up, asphalt}, {{x - 24, y, z - 70}, up, asphalt},
        }};
        const std::array indices{0u, 1u, 2u, 0u, 2u, 3u};
        const Mesh surface(std::as_bytes(std::span{vertices}), indices, VertexBufferLayout(sizeof(ColoredVertex), {
            {0, 3, GL_FLOAT, GL_FALSE, offsetof(ColoredVertex, position)},
            {1, 3, GL_FLOAT, GL_FALSE, offsetof(ColoredVertex, normal)},
            {2, 3, GL_FLOAT, GL_FALSE, offsetof(ColoredVertex, color)},
        }));
        const RenderQueue ground{{surface, *runway, glm::mat4{1}, false}};
        const auto marking = [&](float halfSpan, float across) {
            const glm::vec3 eye{x + across - halfSpan / 64, y + 100, z + halfSpan / 64};
            const auto projection = glm::orthoRH_NO(-halfSpan, halfSpan, -halfSpan, halfSpan, 1.0f, 200.0f);
            const auto view = glm::lookAtRH(eye, eye - up, {0, 0, -1});
            renderer.renderScene(ground, {}, environment, {64, 64, projection, view, eye});
            return sample()[0];
        };
        require(marking(8, 0) > 215 && marking(8, 2) < 65, "Close runway paint or asphalt color changed");
        const auto subpixelPaint = marking(64, 0);
        require(subpixelPaint > 120 && subpixelPaint < 145, "Subpixel runway paint did not retain fractional coverage");
    }

    void exercise(const char* capturePath)
    {
        Renderer renderer;
        exerciseFlightShading(renderer);
        Terrain terrain(42617u);
        TerrainStreamer streamer(terrain);
        const auto started = Clock::now();
        // Edit while CPU meshes are in flight. Completed stale revisions must be retried.
        streamer.update({0,0});
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
        const auto affected = terrain.carveCrater({128,terrain.heightAt(128,128),128},{0,1,0},{0,-70,0});
        require(!affected.empty(), "Crater failed during background streaming");
        streamer.refresh(affected);
        settle(streamer,{0,0});
        const auto initial = streamer.stats();
        require(std::ranges::all_of(initial.tilesByLevel,[](auto count) { return count > 0; }), "Not all LOD levels reached the GPU");
        require(initial.residentTiles <= TerrainLod::plan({0,0}).leaves.size() * 2, "Resident cache exceeded its budget");
        const auto baseline = static_cast<std::size_t>((2 * TerrainStreamer::viewRadius + 1) *
            (2 * TerrainStreamer::viewRadius + 1)) * Terrain::cellsPerChunk * Terrain::cellsPerChunk * 2;
        require(initial.triangles < baseline / 6, "LOD does not substantially reduce horizon geometry");
        std::cout << "8 km horizon: " << streamer.visibleTiles().size() << " selected tiles, " << initial.triangles
                  << " triangles vs " << baseline << " minimum at full detail; filled in "
                  << std::chrono::duration<double>(Clock::now()-started).count() << " s\n";

        const auto material = createVertexColorMaterial();
        SceneEnvironment environment;
        environment.ambientLight = glm::vec3{0.48f};
        environment.sky.color = {0.62f,0.76f,0.87f};
        environment.fog = {true,environment.sky.color,TerrainStreamer::viewDistance * 0.55f,TerrainStreamer::viewDistance};
        SceneLighting lights;
        lights.directional.direction = glm::normalize(glm::vec3{0.72f,-0.55f,0.42f});
        lights.directional.color = glm::vec3{0.52f};
        lights.directional.shadowExtent = 480;
        lights.directional.shadows = {256,850,64,1.5f,2};
        const auto draw = [&](bool wireframe) {
            const glm::vec3 eye{40,terrain.heightAt(40,180)+300,180};
            lights.directional.shadowCenter = {eye.x,terrain.heightAt(eye.x,eye.z)+100,eye.z};
            RenderQueue queue;
            streamer.submit(queue,*material,wireframe);
            require(queue.size() == streamer.visibleTiles().size(), "Streamer submitted cached or duplicate meshes");
            for (std::size_t i = 0; i < queue.size(); ++i)
                require(queue[i].castsShadow == (streamer.visibleTiles()[i].level <= 1), "Distant terrain casts expensive shadows");
            const auto projection = glm::perspectiveRH_NO(glm::radians(64.0f),960.0f/540,1.0f,TerrainStreamer::viewDistance*2);
            const auto view = glm::lookAtRH(eye,glm::vec3{500,100,-2400},glm::vec3{0,1,0});
            renderer.renderScene(queue,lights,environment,{960,540,projection,view,eye});
            glFinish();
            require(glGetError() == GL_NO_ERROR, "LOD terrain rendering produced an OpenGL error");
        };
        draw(false);
        if (capturePath) capture(capturePath,960,540);
        draw(true);

        // Resident near terrain must update immediately, and the far representations must
        // eventually match the same edit without dropping coverage.
        RenderQueue before;
        streamer.submit(before,*material);
        std::uint64_t previous = 0;
        const auto visibleBefore = streamer.visibleTiles();
        for (std::size_t i = 0; i < before.size(); ++i)
            if (visibleBefore[i] == TerrainTile{{1,1},0}) previous = before[i].mesh.id();
        before.clear();
        const auto edit = terrain.carveCrater({144,terrain.heightAt(144,144),144},{0,1,0},{0,-70,0});
        streamer.refresh(edit);
        RenderQueue after;
        streamer.submit(after,*material);
        bool replaced = false;
        for (std::size_t i = 0; i < after.size(); ++i)
            if (streamer.visibleTiles()[i] == TerrainTile{{1,1},0}) replaced = after[i].mesh.id() != previous;
        require(previous != 0 && replaced, "Detailed crater mesh was not refreshed immediately");
        after.clear();
        settle(streamer,{0,0});

        // The gameplay path keeps the previous mesh during CPU work and swaps in
        // the edited version through the normal, budgeted upload queue.
        const auto meshForEditedTile=[&] {
            RenderQueue queue;
            streamer.submit(queue,*material);
            for (std::size_t i=0; i<queue.size(); ++i)
                if (streamer.visibleTiles()[i]==TerrainTile{{1,1},0}) return queue[i].mesh.id();
            return std::uint64_t{0};
        };
        const auto oldMesh=meshForEditedTile();
        const auto deferred=terrain.carveCrater({150,terrain.heightAt(150,144),144},{0,1,0},{0,-70,0});
        require(!deferred.empty(),"Deferred crater failed to edit terrain");
        streamer.refresh(deferred,false);
        require(meshForEditedTile()==oldMesh,"Deferred refresh rebuilt the mesh on the calling thread");
        settle(streamer,{0,0});
        require(meshForEditedTile()!=oldMesh,"Deferred terrain mesh failed to reach the GPU");

        // Cross several boundaries in both directions, including the origin. Every old
        // cell in the shared horizon must remain covered during refinement/coarsening.
        for (const ChunkCoord next : {ChunkCoord{1,1}, {-1,-1}, {-17,5}, {32,0}, {0,0}})
        {
            const auto old = coverage(streamer.visibleTiles());
            const auto plan = TerrainLod::plan(next);
            std::vector<TerrainTile> desired(plan.leaves.begin(),plan.leaves.end());
            const auto wanted = coverage(desired);
            streamer.update(next);
            const auto during = coverage(streamer.visibleTiles());
            for (const auto coord : old)
                if (wanted.contains(coord)) require(during.contains(coord), "Camera movement opened a streaming hole");
            settle(streamer,next);
            require(streamer.stats().residentTiles <= plan.leaves.size() * 2, "Movement leaked obsolete LOD meshes");
        }
        // Abandon work repeatedly and teleport, exercising pruning of queued/ready tiles.
        for (int i = 0; i < 12; ++i) streamer.update({i*17,-i*17});
        settle(streamer,{-128,128});
        require(streamer.stats().residentTiles <= TerrainLod::plan({-128,128}).leaves.size() * 2, "Teleport leaked distant meshes");
        std::cout << "GPU uploads, crater refresh, normal/wireframe rendering, LOD transitions, and cache eviction passed\n";
    }
}

int main(int argc, char** argv)
{
    try
    {
        require(Window::initializePlatform(),"Terrain streamer tests require a display");
        glfwWindowHint(GLFW_VISIBLE,GLFW_FALSE);
        Window window(960,540,"Terrain LOD tests");
        exercise(argc > 1 ? argv[1] : nullptr);
        return EXIT_SUCCESS;
    }
    catch (const std::exception& error) { std::cerr << error.what() << '\n'; return EXIT_FAILURE; }
}
