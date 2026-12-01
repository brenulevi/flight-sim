#include <array>
#include <cmath>
#include <chrono>
#include <cstdlib>
#include <exception>
#include <iostream>
#include <stdexcept>
#include <thread>

#include <entt/entity/registry.hpp>

#include "physics/physics_world.h"
#include "terrain/terrain.h"
#include "terrain/terrain_collision.h"

namespace
{
    constexpr float step = 1.0f / 120.0f;

    void require(bool condition, const char* message)
    {
        if (!condition)
        {
            throw std::runtime_error(message);
        }
    }

    entt::entity createBox(entt::registry& entities, PhysicsWorld& physics, const glm::vec3& position)
    {
        const auto box = entities.create();
        entities.emplace<Transform>(box, Transform{position});
        physics.attachBox(box, glm::vec3{0.5f}, 1.0f, {.restitution = 0.0f});
        return box;
    }

    void staticMeshContacts()
    {
        entt::registry entities;
        PhysicsWorld physics(entities);
        const auto ground = entities.create();
        entities.emplace<Transform>(ground, Transform{{12.0f, 0.0f, 12.0f}});
        constexpr std::array vertices{
            glm::vec3{-10, 0, -10}, glm::vec3{-10, 0, 10},
            glm::vec3{10, 0, 10}, glm::vec3{10, 0, -10},
        };
        constexpr std::array indices{0u, 1u, 2u, 0u, 2u, 3u};
        physics.attachStaticMesh(ground, vertices, indices);
        const auto box = createBox(entities, physics, {12, 5, 12});
        require(physics.dynamicBodyPositions().size() == 1, "Static meshes counted as dynamic bodies");
        physics.watchStaticImpacts(box);
        bool impactSeen = false;
        for (int frame = 0; frame < 360; ++frame)
        {
            physics.update(step);
            if (const auto impact = physics.takeStaticImpact())
            {
                require(impact->normal.y > 0.9f, "Contact normal points into the floor");
                require(std::abs(impact->point.y) < 0.1f, "Contact point is off the floor");
                require(impact->closingSpeed > 0.0f && impact->velocity.y < 0.0f,
                        "Impact lost its incoming velocity");
                impactSeen = true;
            }
        }
        require(impactSeen, "Falling box produced no static impact");
        require(std::abs(physics.bodyState(box).transform.position.y - 0.5f) < 0.1f,
                "Box did not settle on the translated static mesh");
        require(!physics.takeStaticImpact(), "Taking an impact did not consume it");

        entities.destroy(ground);
        physics.resetBody(box, {{12, 5, 12}}, {0, -10, 0}, glm::vec3{0});
        for (int frame = 0; frame < 120; ++frame)
        {
            physics.update(step);
        }
        require(physics.bodyState(box).transform.position.y < -1.0f, "Destroyed collider still blocks bodies");
        entities.destroy(box);
        require(physics.dynamicBodyPositions().empty(), "Destroyed dynamic body remains in physics");
    }

    void terrainRefreshAndStreaming()
    {
        entt::registry entities;
        Terrain terrain(42617u);
        PhysicsWorld physics(entities);
        constexpr float x = Terrain::chunkSize * 0.5f + Terrain::cellSize * 0.5f;
        constexpr float z = Terrain::chunkSize * 0.5f + Terrain::cellSize * 0.5f;
        const float originalHeight = terrain.heightAt(x, z);
        const auto box = createBox(entities, physics, {x, originalHeight + 5.0f, z});
        {
            TerrainCollision collision(entities, physics, terrain);
            collision.update();
            require(entities.view<Transform>().size() == 2, "Terrain collision did not load one nearby chunk");
            for (int frame = 0; frame < 480; ++frame)
            {
                collision.update();
                physics.update(step);
            }
            const float restingHeight = physics.bodyState(box).transform.position.y;
            require(std::abs(restingHeight - originalHeight - 0.5f) < 0.2f,
                    "Box did not settle on the generated terrain");

            bool refreshed = false;
            physics.update(step, {}, [&] {
                const auto affected = terrain.carveCrater({x, originalHeight, z}, {0, 1, 0}, {0, -42, 0});
                require(!affected.empty(), "Crater did not change any terrain chunks");
                collision.refresh(affected);
                refreshed = true;
            });
            require(refreshed, "Post-step callback did not refresh collision");
            for (int frame = 0; frame < 480; ++frame)
            {
                collision.update();
                physics.update(step);
            }
            const float craterHeight = physics.bodyState(box).transform.position.y;
            require(craterHeight < restingHeight - 1.0f, "Crater refresh did not wake the resting box");
            require(std::abs(craterHeight - terrain.heightAt(x, z) - 0.5f) < 0.25f,
                    "Crater collider does not match the changed terrain");

            const glm::vec3 farPosition{x + 4 * Terrain::chunkSize, originalHeight + 5.0f, z};
            physics.resetBody(box, {farPosition}, glm::vec3{0}, glm::vec3{0});
            collision.update();
            require(entities.view<Transform>().size() == 2, "Streaming retained unused terrain colliders");
            physics.detachBody(box);
            collision.update();
            require(entities.view<Transform>().size() == 1, "Terrain colliders remained without dynamic bodies");

            physics.attachBox(box, glm::vec3{0.5f}, 1.0f);
            collision.update();
            require(entities.view<Transform>().size() == 2, "Terrain did not reload after body reattachment");
        }
        require(entities.view<Transform>().size() == 1, "Terrain collision destructor left collider entities behind");
    }

    void volumetricEdits()
    {
        Terrain terrain(42617u);
        const float x=66.25f,z=66.25f;
        const float top=terrain.heightAt(x,z);
        const glm::vec3 cave{x,top-4,z};
        const auto changed=terrain.carveCrater(cave,{0,1,0},{0,-30,0});
        require(!changed.empty() && !terrain.solidAt(cave),"Subsurface impact did not remove volume");
        require(terrain.solidAt({x,top-0.25f,z}) && terrain.heightAt(x,z)==top,"Subsurface cavity removed its intact roof");
        const auto first=terrain.buildChunk(Terrain::chunkAt(x,z));
        bool ceiling=false;
        for (const auto& v : first.vertices)
            if (v.normal.y < -0.9f && v.position.y<top && v.position.y>cave.y) ceiling=true;
        require(ceiling,"Cavity mesh has no downward-facing ceiling");
        const auto rebuilt=terrain.buildChunk(Terrain::chunkAt(x,z));
        require(rebuilt.indices==first.indices && rebuilt.revision==first.revision,"Rebuilding a chunk lost its volume edits");

        // Edits and their meshing halo must invalidate chunks on both sides of zero.
        Terrain negative(42617u);
        const float borderTop=std::min(negative.heightAt(-0.25f,z),negative.heightAt(0.25f,z));
        const auto border=negative.carveCrater({0,borderTop,z},{0,1,0},{0,-30,0});
        bool west=false,east=false;
        for (const auto coord : border) { west|=coord.x==-1; east|=coord.x==0; }
        require(west && east,"Fine terrain edit did not cross a negative chunk boundary");
        require(!negative.solidAt({-0.25f,borderTop-0.25f,z}) && !negative.solidAt({0.25f,borderTop-0.25f,z}),"Negative fine voxel coordinates alias positive coordinates");
        negative.buildChunk({-1,0}); negative.buildChunk({0,0});
    }

    void deferredCollisionRefresh()
    {
        entt::registry entities;
        PhysicsWorld physics(entities);
        Terrain terrain(42617u);
        const float x=66,z=66,top=terrain.heightAt(x,z);
        const auto box=createBox(entities,physics,{x,top+0.5f,z});
        {
            TerrainCollision collision(entities,physics,terrain);
            collision.update();
            const auto edit=terrain.carveCrater({x,top,z},{0,1,0},{0,-42,0});
            collision.refresh(edit,false);
            // A second edit can invalidate a queued/in-flight mesh. The eventual
            // collider must use the latest revision, without leaving a collision gap.
            const auto second=terrain.carveCrater({x,terrain.heightAt(x,z),z},{0,1,0},{0,-42,0});
            collision.refresh(second,false);
            const auto deadline=std::chrono::steady_clock::now()+std::chrono::seconds(3);
            bool settled=false;
            while (std::chrono::steady_clock::now()<deadline)
            {
                collision.update();
                physics.update(step);
                const auto body=physics.bodyState(box);
                if (std::abs(body.transform.position.y-terrain.heightAt(x,z)-0.5f)<0.15f && std::abs(body.linearVelocity.y)<0.1f)
                {
                    settled=true;
                    break;
                }
                std::this_thread::sleep_for(std::chrono::milliseconds(1));
            }
            require(settled,"Deferred collision refresh failed to install the latest terrain edit and wake the box");
            require(entities.view<Transform>().size()==2,"Deferred refresh leaked collider entities");
            // Destroy with work pending: the worker must join before terrain/registry teardown.
            const auto last=terrain.carveCrater({x,terrain.heightAt(x,z),z},{0,1,0},{0,-42,0});
            collision.refresh(last,false);
        }
        require(entities.view<Transform>().size()==1,"Deferred collider destruction retained entities");
    }
}

int main()
{
    try
    {
        staticMeshContacts();
        terrainRefreshAndStreaming();
        volumetricEdits();
        deferredCollisionRefresh();
        std::cout << "Static contacts, collider lifetime, terrain streaming, and crater refresh passed\n";
        return EXIT_SUCCESS;
    }
    catch (const std::exception& error)
    {
        std::cerr << error.what() << '\n';
        return EXIT_FAILURE;
    }
}
