#include <chrono>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <stdexcept>
#include <entt/entity/registry.hpp>
#include <glm/geometric.hpp>
#include "flight/aircraft_crush.h"
#include "terrain/terrain.h"
#include "terrain/terrain_collision.h"

// Headless crash scenarios for the crush model, wired like AircraftInstance but without meshes.
namespace
{
    void require(bool condition, const std::string& message) { if (!condition) throw std::runtime_error(message); }

    // A level 3x4 block of columns so scenarios are not decided by terrain steps.
    glm::vec3 flatGround(const Terrain& terrain)
    {
        for (int z=0; z<400; ++z) for (int x=0; x<400; ++x)
        {
            const float cx=x*4.0f+2, cz=z*4.0f+2, top=terrain.solidCeiling(cx,cz);
            bool flat=true;
            for (int dz=-4; dz<=4 && flat; ++dz) for (int dx=-4; dx<=4 && flat; ++dx)
                flat=terrain.solidCeiling(cx+dx*4,cz+dz*4)==top;
            if (flat) return {cx,top,cz};
        }
        throw std::runtime_error("No flat terrain found");
    }

    struct Result
    {
        AircraftStructure structure;
        float maxUpward=0, maxDeceleration=0, finalSpeed=0, penetration=0;
        std::size_t crushed=0;
        int craters=0;
        std::array<std::size_t,7> lost{};
        double worstStepMs=0;
        glm::vec3 angular{0};
        Transform pose;
    };

    // Voxels by region: airframe, left wing, right wing, tail and other surfaces.
    std::array<std::size_t,7> tally(const AircraftStructure& structure)
    {
        std::array<std::size_t,7> result{};
        for (const auto& voxel : structure.voxels())
        {
            const auto p=voxel.center;
            if (!voxelInfo(voxel.material).lifting && voxel.part==0) ++result[0];
            else if (p.z<1.5f && std::abs(p.x)>0.6f) ++result[p.x<0 ? 1 : 2];
            else ++result[3];
        }
        return result;
    }

    // Mirrors FlightWorld: craters are carved from crush events and colliders rebuild asynchronously.
    Result simulate(const Transform& start, glm::vec3 velocity, glm::vec3 angular, float seconds)
    {
        Terrain terrain(42617u);
        entt::registry entities;
        PhysicsWorld physics(entities);
        TerrainCollision collision(entities,physics,terrain);
        Result result;
        auto& structure=result.structure;
        AircraftCrush crush(terrain);
        crush.rebuild(structure);
        std::array<std::size_t,7> initial;
        initial=tally(structure);
        const auto e=entities.create();
        entities.emplace<Transform>(e,start);
        physics.attachCompound(e,structure.colliders(),structure.mass(),{.friction=0.65f,.restitution=0,.damping=0});
        physics.resetBody(e,start,velocity,angular);
        bool crushing=true, colliderDirty=false, dirty=false, alive=true;
        float craterCooldown=0;
        const auto setCrushing=[&](bool value) {
            if (value==crushing) return;
            crushing=value;
            physics.setStaticContactResponse(e,{.friction=AircraftCrush::contactFriction,.restitution=0,.sensor=value,.rigidClosingSpeedLimit=AircraftCrush::rigidClosingSpeedLimit});
        };
        setCrushing(false);
        const auto remove=[&](std::span<const std::size_t> indices) {
            for (const auto i : indices)
            {
                const auto& v=crush.voxel(i);
                if (structure.remove(v.part,v.cell)) { ++result.crushed; dirty=colliderDirty=true; }
                crush.kill(i);
            }
        };
        const auto sync=[&] {
            colliderDirty=false;
            if (structure.count()) physics.replaceCompound(e,structure.colliders(),std::max(1.0f,structure.mass()));
        };
        float lastSpeed=glm::length(velocity);
        for (int frame=0; frame<static_cast<int>(seconds*60) && alive; ++frame)
        {
            collision.update();
            physics.update(1.0f/60,[&](float dt) {
                const auto clock=std::chrono::steady_clock::now();
                const auto body=physics.bodyState(e);
                physics.applyForceAndTorque(e,{0,-9.81f/physics.massProperties(e).inverseMass,0},glm::vec3{0});
                constexpr glm::vec3 reach{12.0f};
                const bool stale=collision.stale(body.transform.position-reach,body.transform.position+reach);
                auto step=crush.predict(body,physics.massProperties(e),dt,stale);
                if (step.impact && step.impact->closingSpeed>=6 && craterCooldown<=0)
                {
                    craterCooldown=0.12f;
                    ++result.craters;
                    collision.refresh(terrain.carveCrater(step.impact->point,step.impact->normal,step.impact->velocity),false);
                }
                craterCooldown-=dt;
                if (step.contact && !step.crushing && colliderDirty) sync();
                setCrushing(step.crushing);
                if (step.crushing) physics.setVelocity(e,step.linearVelocity,step.angularVelocity);
                remove(step.worn);
                result.worstStepMs=std::max(result.worstStepMs,std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-clock).count());
            },[&] {
                const auto clock=std::chrono::steady_clock::now();
                if (crushing) remove(crush.crushed(physics.bodyState(e)));
                const auto body=physics.bodyState(e);
                result.maxUpward=std::max(result.maxUpward,body.linearVelocity.y);
                const float speed=glm::length(body.linearVelocity);
                result.maxDeceleration=std::max(result.maxDeceleration,(lastSpeed-speed)*120);
                lastSpeed=speed;
                result.worstStepMs=std::max(result.worstStepMs,std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-clock).count());
            });
            if (dirty)
            {
                dirty=false;
                structure.separate();
                if (structure.count()<150) { alive=false; break; }
                sync();
                crush.rebuild(structure);
            }
        }
        const auto remaining=tally(structure);
        for (std::size_t i=0; i<initial.size(); ++i) result.lost[i]=initial[i]-remaining[i];
        if (alive)
        {
            const auto body=physics.bodyState(e);
            result.finalSpeed=glm::length(body.linearVelocity);
            result.angular=body.angularVelocity;
            result.pose=body.transform;
        }
        return result;
    }

    void report(const char* name, const Result& r)
    {
        std::cout<<name<<": crushed "<<r.crushed<<" (airframe "<<r.lost[0]<<", wings "<<r.lost[1]<<'/'<<r.lost[2]
                 <<") max up "<<r.maxUpward<<" m/s, peak decel "<<r.maxDeceleration/9.81f<<" g, final speed "<<r.finalSpeed
                 <<" m/s, craters "<<r.craters<<", worst step "<<r.worstStepMs<<" ms\n";
    }
}

int main()
{
    try
    {
        const auto ground=flatGround(Terrain(42617u));
        const auto level=glm::quat{1,0,0,0};
        const auto noseDown=glm::angleAxis(glm::radians(-90.0f),glm::vec3{1,0,0});

        // Lowest voxel of the intact airframe, to start each case just above the ground.
        float bottom=0;
        for (const auto& v : AircraftStructure{}.voxels()) bottom=std::min(bottom,v.center.y-0.05f);

        auto settle=simulate({ground+glm::vec3{0,-bottom+0.05f,0},level},{0,0,0},glm::vec3{0},3);
        report("Settle from 5 cm",settle);
        require(settle.crushed<=3,"A gentle touchdown crushed the structure");
        require(settle.maxUpward<0.3f && settle.finalSpeed<0.2f,"A gentle touchdown bounced or never came to rest");
        // No landing gear: a 2.4 m/s belly drop (about 3 kJ) dents the keel by roughly that much crush energy.
        auto drop=simulate({ground+glm::vec3{0,-bottom+0.3f,0},level},{0,0,0},glm::vec3{0},3);
        report("Belly drop from 0.3 m",drop);
        require(drop.crushed>0 && drop.crushed<60 && drop.lost[1]+drop.lost[2]==0,"A belly drop did not dent only the keel");
        require(drop.maxUpward<0.3f && drop.finalSpeed<0.2f,"A belly drop bounced or never came to rest");

        float nose=0;
        for (const auto& v : AircraftStructure{}.voxels()) nose=std::min(nose,v.center.z-0.05f);
        const auto dive=[&](float speed) {
            return simulate({ground+glm::vec3{0,-nose+0.2f,0},noseDown},{0,-speed,0},glm::vec3{0},4);
        };
        auto slow=dive(15); report("Dive 15 m/s",slow);
        auto medium=dive(30); report("Dive 30 m/s",medium);
        auto fast=dive(45); report("Dive 45 m/s",fast);
        auto fatal=dive(70); report("Dive 70 m/s",fatal);
        require(slow.crushed>0 && slow.crushed<medium.crushed && medium.crushed<fast.crushed && fast.crushed<fatal.crushed,
                "Crushed volume does not grow with impact energy");
        require(slow.maxUpward<1 && medium.maxUpward<1 && fast.maxUpward<1,"A dive rebounded instead of crushing");
        require(medium.lost[1]+medium.lost[2]<medium.lost[0],"A 30 m/s nose-in crushed more wing than fuselage");
        require(medium.maxDeceleration/9.81f<120,"Crush deceleration is unphysically high");
        AircraftStructure intact;
        require(fatal.structure.count()<intact.count()*0.45f,"A 70 m/s dive left most of the aircraft intact");

        const auto bank=glm::angleAxis(glm::radians(-25.0f),glm::vec3{0,0,1});
        // No aerodynamics here, so keep the strike short: the tip touches, the fuselage must not.
        auto tip=simulate({ground+glm::vec3{0,2.2f,0},bank},{0,-3,-40},glm::vec3{0},0.25f);
        report("Banked wingtip strike",tip);
        require(tip.lost[2]>0 && tip.lost[1]==0,"A right-wing-low strike did not damage only the right wing");
        require(tip.lost[0]==0 && glm::length(tip.angular)>0.2f,"A wingtip strike reached the fuselage or produced no rotation");

        auto slide=simulate({ground+glm::vec3{0,-bottom+0.02f,0},level},{0,-1.5f,-35},glm::vec3{0},2);
        report("Belly slide 35 m/s",slide);
        require(slide.maxUpward<1,"A belly slide bounced");
        require(slide.finalSpeed<34,"A belly slide had no friction");
        const auto up=slide.pose.rotation*glm::vec3{0,1,0};
        require(up.y>0.8f,"A belly slide flipped the aircraft");
        require(slide.crushed<600,"A short belly slide ground away the airframe");
        std::cout<<"Crush scenarios passed\n";
        return EXIT_SUCCESS;
    }
    catch (const std::exception& error) { std::cerr<<error.what()<<'\n'; return EXIT_FAILURE; }
}
