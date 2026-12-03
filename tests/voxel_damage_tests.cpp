#include <cmath>
#include <cstdlib>
#include <iostream>
#include <stdexcept>
#include <entt/entity/registry.hpp>
#include <glm/geometric.hpp>
#include "flight/aircraft_structure.h"
#include "flight/flight_world.h"
#include "terrain/airfield.h"
#include "terrain/terrain_collision.h"
#include "effects/aircraft_debris.h"

namespace
{
    void require(bool condition, const char* message) { if (!condition) throw std::runtime_error(message); }
    std::array<glm::vec3,7> at(glm::vec3 p) { std::array<glm::vec3,7> result; result.fill(p); return result; }

    void meshingAndConnectivity()
    {
        VoxelGrid grid({-1,-1,-1},{4,4,4},0.1f);
        for (int z=0; z<4; ++z) for (int y=0; y<4; ++y) for (int x=0; x<4; ++x) grid.set({x,y,z},1);
        const std::array palette{glm::vec3{0},glm::vec3{1}};
        const auto mesh=grid.mesh(palette);
        require(mesh.indices.size()==36,"Solid volume did not merge into six faces");
        for (std::size_t i=0; i<mesh.indices.size(); i+=3)
        {
            const auto& a=mesh.vertices[mesh.indices[i]];
            const auto& b=mesh.vertices[mesh.indices[i+1]];
            const auto& c=mesh.vertices[mesh.indices[i+2]];
            require(glm::dot(glm::cross(b.position-a.position,c.position-a.position),a.normal)>0,"Voxel triangle winding faces inward");
        }
        const auto boxes=grid.boxes(500);
        require(boxes.size()==1,"Solid volume did not merge into one collision box");
        require(std::abs(boxes[0].halfExtents.x-0.2f)<1e-5f,"Merged box size differs from voxels");
        for (int z=0; z<4; ++z) for (int y=0; y<4; ++y) grid.set({2,y,z},0);
        const auto fragments=grid.detach([](glm::vec3 p) { return p.x < -0.85f; });
        require(fragments.size()==1 && fragments[0].count()==16 && grid.count()==32,"Disconnected component was not detached precisely");
    }

    void progressiveDamage()
    {
        AircraftStructure structure;
        Aircraft aircraft;
        require(std::abs(structure.mass()-Aircraft::mass)<5.0f,"Intact voxel aircraft mass is wrong");
        require(structure.partCount()==5,"The stock airplane should have an airframe and four control groups");
        for (std::size_t i=0; i<structure.partCount(); ++i) require(structure.part(i).count()>0,"Voxelized aircraft part is empty");
        std::vector<AircraftFragment> fragments;
        require(structure.cut(at({4.2f,-0.12f,-0.2f}),0.45f,fragments),"Wingtip contact did not remove voxels");
        structure.updateAircraft(aircraft);
        require(!aircraft.crashed,"Wingtip damage ended flight");
        require(aircraft.integrity.wingFraction(1)<0.99f && aircraft.integrity.wingFraction(1)>0.5f,"Wingtip damage did not reduce the appropriate lift area");
        require(aircraft.integrity.wingFraction(0)>0.999f,"Wingtip contact damaged the opposite wing");
        require(aircraft.currentMass<Aircraft::mass && aircraft.integrity.engine>0.999f,"Wingtip damage has invalid mass or engine health");
        fragments.clear();
        require(structure.cut(at({1.5f,-0.12f,-0.1f}),1.0f,fragments),"Wing spar cut missed");
        structure.updateAircraft(aircraft);
        require(!fragments.empty(),"Severed wing did not create connected fragments");
        require(aircraft.integrity.wingFraction(1)<0.2f &&
                std::ranges::none_of(aircraft.aero.strips,[](const AeroStrip& strip) { return strip.control==1; }),
                "Severed wing retained lift or aileron authority");
        structure.reset(); structure.updateAircraft(aircraft);
        require(!aircraft.crashed && aircraft.integrity.wingFraction(1)>0.999f && std::abs(aircraft.currentMass-structure.mass())<0.02f,"Reset did not restore aircraft structure");
        fragments.clear();
        structure.cut(at({0,0,-3.2f}),0.85f,fragments);
        structure.updateAircraft(aircraft);
        require(aircraft.integrity.engine<0.5f && !aircraft.crashed,"Engine damage should allow gliding");
        fragments.clear();
        structure.cut(at({0,0,0}),20,fragments);
        structure.updateAircraft(aircraft);
        require(aircraft.crashed && structure.colliders().empty(),"Complete destruction retained a solid aircraft");
        const auto gone=calculateFlightForces({{{0,400,0}},{0,0,-55},{0,0,0}},aircraft,1.0f/120);
        require(glm::length(gone.force)<0.01f && glm::length(gone.torque)<0.01f,"Destroyed aircraft still produces aerodynamic forces");
    }

    void aerodynamicConsequences()
    {
        BodyState body{{{0,380,0}}, {0,0,-55}, {0,0,0}};
        Aircraft intact;
        intact.keyboardSteering=true;
        const auto baseline=calculateFlightForces(body,intact,1.0f/120);
        auto left=intact, right=intact;
        for (const float side : {-1.0f, 1.0f})
        {
            AircraftStructure structure;
            std::vector<AircraftFragment> fragments;
            structure.cut(at({side*3.4f,-0.12f,-0.3f}),1.3f,fragments);
            structure.updateAircraft(side<0 ? left : right);
        }
        const auto leftForces=calculateFlightForces(body,left,1.0f/120);
        const auto rightForces=calculateFlightForces(body,right,1.0f/120);
        require(leftForces.force.y<baseline.force.y*0.8f,"Lost wing area did not reduce lift");
        require(leftForces.torque.z>1000 && rightForces.torque.z<-1000,"Asymmetric lift did not create opposite roll moments");
        auto powerless=intact;
        for (auto& engine : powerless.aero.engines) engine.health=0;
        const auto glide=calculateFlightForces(body,powerless,1.0f/120);
        require(glide.force.z>baseline.force.z+1000 && std::abs(glide.force.y-baseline.force.y)<0.01f*baseline.force.y,
                "Engine loss removed lift or retained thrust");
        auto wreck=left; wreck.crashed=true;
        entt::registry entities;
        PhysicsWorld physics(entities);
        const auto e=entities.create(); entities.emplace<Transform>(e,body.transform);
        physics.attachBox(e,{1,0.1f,1},wreck.currentMass);
        physics.resetBody(e,body.transform,body.linearVelocity,glm::vec3{0});
        physics.update(1.0f/120,[&](float seconds) { stepAircraft(physics,e,wreck,seconds); });
        require(wreck.telemetry.airspeed>50 && physics.bodyState(e).angularVelocity.z>0,"Wreck stopped receiving surviving aerodynamic forces");
    }

    void shapeReplacement()
    {
        entt::registry entities;
        PhysicsWorld physics(entities);
        const auto e=entities.create(); entities.emplace<Transform>(e,Transform{{0,100,0}});
        const std::array boxes{BoxCollider{{-2,0,0},{1,0.1f,0.5f},100},BoxCollider{{2,0,0},{1,0.1f,0.5f},100}};
        physics.attachCompound(e,boxes,80);
        physics.resetBody(e,{{0,100,0}},{0,0,-20},{0,0,1});
        const auto before=physics.bodyState(e);
        physics.replaceCompound(e,std::span(boxes).last<1>(),40);
        const auto after=physics.bodyState(e);
        require(glm::length(after.transform.position-before.transform.position)<1e-5f,"Shape change moved the entity origin");
        require(after.centerOfMass.x>1.9f && std::abs(after.linearVelocity.y-2)<1e-4f,"Shape change lost the center-of-mass velocity field");
        physics.update(1.0f/120);
        require(std::isfinite(physics.bodyState(e).linearVelocity.y),"Updated shape has invalid mass properties");
    }

    void physicalWingtipContact()
    {
        entt::registry entities;
        PhysicsWorld physics(entities);
        Terrain terrain(42617u);
        AircraftStructure structure;
        const auto e=entities.create();
        const float ground=terrain.heightAt(66,66);
        const Transform pose{{66,ground+1.2f,66},glm::angleAxis(-0.2f,glm::vec3{0,0,1})};
        entities.emplace<Transform>(e,pose);
        physics.attachCompound(e,structure.colliders(),structure.mass());
        physics.resetBody(e,pose,{0,-12,0},glm::vec3{0});
        physics.watchStaticImpacts(e);
        TerrainCollision collision(entities,physics,terrain);
        bool hit=false;
        for (int step=0; step<60 && !hit; ++step)
        {
            collision.update();
            physics.update(1.0f/120,{},[&] {
                const auto impact=physics.takeStaticImpact();
                if (!impact || impact->closingSpeed<6) return;
                const auto body=physics.bodyState(e);
                const auto point=glm::conjugate(body.transform.rotation)*(impact->point-body.transform.position);
                require(point.x>3.5f,"Tilted aircraft did not contact the right wingtip first");
                std::vector<AircraftFragment> fragments;
                require(structure.cut(at(point),0.16f+impact->closingSpeed*0.018f,fragments),"Actual contact missed the voxel wing");
                Aircraft aircraft; structure.updateAircraft(aircraft);
                require(!aircraft.crashed && aircraft.integrity.wingFraction(0)>0.999f && aircraft.integrity.wingFraction(1)<0.999f,
                        "Physical wingtip contact did not produce local flyable damage");
                physics.replaceCompound(e,structure.colliders(),structure.mass());
                hit=true;
            });
        }
        require(hit,"Aircraft never contacted terrain");
    }

    void sustainedFlight()
    {
        entt::registry entities;
        PhysicsWorld physics(entities);
        AircraftStructure structure;
        Aircraft aircraft;
        const auto e=entities.create();
        const Transform pose{{0,400,0},glm::angleAxis(glm::radians(1.8f),glm::vec3{1,0,0})};
        entities.emplace<Transform>(e,pose);
        physics.attachCompound(e,structure.colliders(),structure.mass(),{.damping=0});
        physics.resetBody(e,pose,{0,0,-55},glm::vec3{0});
        structure.updateAircraft(aircraft);
        for (int i=0; i<2400; ++i)
        {
            physics.update(1.0f/120,[&](float seconds) { stepAircraft(physics,e,aircraft,seconds); });
            const auto body=physics.bodyState(e);
            require(std::isfinite(body.transform.position.y) && glm::length(body.angularVelocity)<10,"Intact section aerodynamics became unstable");
        }
        const auto trimmed=physics.bodyState(e);
        require(trimmed.transform.position.y>350 && trimmed.transform.position.y<450,"Intact aircraft no longer holds its flight path");
        std::vector<AircraftFragment> fragments;
        structure.cut(at({4.2f,-0.12f,-0.2f}),0.45f,fragments);
        structure.updateAircraft(aircraft);
        physics.replaceCompound(e,structure.colliders(),aircraft.currentMass);
        for (int i=0; i<600; ++i)
        {
            physics.update(1.0f/120,[&](float seconds) { stepAircraft(physics,e,aircraft,seconds); });
            const auto body=physics.bodyState(e);
            require(std::isfinite(body.transform.position.y) && glm::length(body.angularVelocity)<30,"Damaged section aerodynamics became unstable");
        }
    }

    void debrisInheritsAircraftMotion()
    {
        const std::array<AircraftVoxel,2> voxels{{{{2,0,0},1,0},{{-2,0,0},1,0}}};
        const auto rotation=glm::angleAxis(glm::half_pi<float>(),glm::vec3{0,1,0});
        BodyState body{{{66,100,66},rotation},{0,0,0},{0,0,0},{1,0,0}};
        const StaticImpact impact{{66,98,66},{0,1,0},40,{45,-40,-90}};
        AircraftDebris debris;
        debris.emit(voxels,body,impact,{},{});
        const std::array scatter{debris.system()->particles()[0].velocity,debris.system()->particles()[1].velocity};

        body.linearVelocity={45,-40,-90};
        body.angularVelocity={2,1,0};
        const std::array expected{glm::vec3{44,-38,-90},glm::vec3{48,-46,-90}};
        debris.clear();
        debris.emit(voxels,body,impact,{},{});
        for (std::size_t i=0; i<voxels.size(); ++i)
            require(glm::distance(debris.system()->particles()[i].velocity-scatter[i],expected[i])<1e-4f,
                    "Airborne debris did not inherit aircraft translation and spin");

        debris.clear();
        debris.emit(voxels,body,impact,{},{},true);
        for (std::size_t i=0; i<voxels.size(); ++i)
        {
            const auto& particle=debris.system()->particles()[i];
            const glm::vec3 rebound{expected[i].x,-expected[i].y*particle.collision.restitution,expected[i].z};
            require(glm::distance(particle.velocity,rebound)<1e-4f && particle.velocity.y<1.0f,
                    "Crash debris lost inherited motion or launched above the ground");
        }

        const Terrain runway{42617u,false,true};
        const glm::vec3 ground{Airfield::centerX,Airfield::elevation,Airfield::startZ};
        const AircraftVoxel chip{{0,0,0},1,0};
        const BodyState falling{{ground+glm::vec3{0,0.2f,0}},{0,-60,-45},{0,0,0}};
        debris.clear();
        debris.emit(std::span{&chip,1},falling,{ground,{0,1,0},0,falling.linearVelocity},{},{});
        debris.step(1.0f/60,runway);
        const auto& particle=debris.system()->particles().front();
        require(particle.velocity.y>=0 && particle.velocity.y<1.0f && particle.velocity.z<-20.0f,
                "An airborne fragment bounced too hard or stopped sliding on first contact");
        for (int step=0; step<60; ++step) debris.step(1.0f/60,runway);
        require(particle.settled && std::abs(particle.position.y-ground.y-particle.radius)<1e-4f,
                "Crash debris did not settle on the runway");
    }

    void fatalDestruction()
    {
        AircraftStructure structure;
        std::size_t total=0;
        for (std::size_t i=0; i<structure.partCount(); ++i) total+=structure.part(i).count();
        require(!structure.fatalDamage(),"Intact aircraft has fatal structural damage");
        const auto voxels=structure.obliterate();
        require(voxels.size()==total && total>1000 && total<=AircraftDebris::capacity,"Fatal crash dropped source voxels or exceeded the debris budget");
        require(structure.mass()==0 && structure.colliders().empty() && structure.obliterate().empty(),"Obliteration retained structure or duplicated debris");
        AircraftDebris debris;
        const Terrain terrain(42617u);
        const float ground=terrain.heightAt(66,66);
        const BodyState body{{{66,ground+2,66}},{0,-160,0},{0,0,0}};
        const StaticImpact impact{{66,ground,66},{0,1,0},160,{0,-160,0}};
        const std::vector<glm::quat> rotations(structure.partCount(),glm::quat{1,0,0,0});
        debris.emit(voxels,body,impact,rotations,structure.pivots(),true);
        require(debris.system()->particles().size()==total,"Fatal debris did not represent every source voxel");
        for (const auto& p : debris.system()->particles())
            require(p.shape==ParticleShape::Voxel && p.velocity.y>=0 && p.velocity.y<3.0f &&
                    glm::length(glm::vec2{p.velocity.x,p.velocity.z})<1e-4f && std::abs(p.radius-0.05f)<1e-5f,
                    "Fatal voxel debris has the wrong size, shape, or rebound velocity");
        debris.step(1.0f/60,terrain);
        require(debris.system()->particles().size()==total,"Fatal debris expired before its lifetime");
        debris.clear();
        require(debris.system()->particles().empty(),"Reset retained voxel debris");
        // Lifecycle and bounded overflow use the same path as the full burst.
        debris.emit(std::span(voxels).first(8),body,impact,rotations,structure.pivots(),true);
        for (int i=0; i<540; ++i) debris.step(1.0f/60,terrain);
        require(debris.system()->particles().empty(),"Fatal voxel debris failed to expire");
        structure.reset();
        require(!structure.fatalDamage() && std::abs(structure.mass()-Aircraft::mass)<1.0f,"Reset did not restore an obliterated aircraft");
        // A missing body must never be queried by the terminal aircraft step.
        entt::registry entities;
        PhysicsWorld physics(entities);
        Aircraft aircraft; aircraft.crashed=aircraft.obliterated=true;
        stepAircraft(physics,entities.create(),aircraft,PhysicsWorld::fixedStep);
        const auto forces=calculateFlightForces(body,aircraft,PhysicsWorld::fixedStep);
        require(glm::length(forces.force)==0 && glm::length(forces.torque)==0,"Obliterated aircraft still receives forces");
        std::cout<<"Fatal dive scatters "<<total<<" individual voxels without rigid bodies\n";
    }

    void aircraftCollisions()
    {
        entt::registry entities;
        FlightWorld world(entities, WorldMode::dedicated);
        auto& first = world.addPeerAircraft(1);
        auto& second = world.addPeerAircraft(2);
        const auto intact = first.structure().count();
        const auto loadedMass = first.state().currentMass;
        const auto reverse = glm::angleAxis(glm::pi<float>(), glm::vec3{0,1,0});
        const auto collide = [&](float speed) {
            world.resetPeerAircraft(1);
            world.resetPeerAircraft(2);
            world.clearImpactEffects();
            first.state().aim = {0,0,-1};
            second.state().aim = {0,0,1};
            first.state().throttle = first.state().enginePower = 0;
            second.state().throttle = second.state().enginePower = 0;
            world.physics().resetBody(first.entity(), {{0,1500,4}}, {0,0,-speed}, {});
            world.physics().resetBody(second.entity(), {{0,1500,-4}, reverse}, {0,0,speed}, {});
            bool contacted = false;
            for (int step = 0; step < 60; ++step)
            {
                world.update(PhysicsWorld::fixedStep);
                if (!world.physics().dynamicImpacts().empty())
                {
                    require(world.physics().dynamicImpacts().size() == 1,
                            "Compound aircraft collision reported duplicate impacts for the pair");
                    contacted = true;
                }
                if (contacted && world.bodyState(first).linearVelocity.z > -speed * 0.8f) break;
            }
            require(contacted, "Aircraft collision did not report an impact");
            require(world.bodyState(first).linearVelocity.z > -speed * 0.8f,
                    "Aircraft contact did not slow the first body");
            return std::array{intact - first.structure().count(), intact - second.structure().count()};
        };
        const auto bump = collide(1.0f);
        require(bump[0] == 0 && bump[1] == 0 && world.impactEffects().empty(),
                "Low-energy body contact damaged an aircraft");
        const auto moderate = collide(16.0f);
        require(moderate[0] > 0 && moderate[1] > 0 && world.impactEffects().size() == 1,
                "Aircraft collision did not damage both airframes or report an impact");
        const auto hard = collide(125.0f);
        require(hard[0] > moderate[0] && hard[1] > moderate[1],
                "Higher contact energy did not remove more voxels from both aircraft");
        require(first.state().currentMass < loadedMass && second.state().currentMass < loadedMass,
                "Collision damage did not update both aircraft masses");
        require(first.state().leakingTanks == 0 && second.state().leakingTanks == 0,
                "An aircraft collision started a projectile fuel leak");

        world.resetPeerAircraft(1);
        world.resetPeerAircraft(2);
        const auto vertical = glm::angleAxis(glm::half_pi<float>(), glm::vec3{1,0,0});
        first.state().aim = {0,0,-1};
        second.state().aim = {0,1,0};
        world.physics().resetBody(first.entity(), {{0,1500,6}}, {0,0,-180}, {});
        world.physics().resetBody(second.entity(), {{0,1500,0}, vertical}, {}, {});
        for (int step = 0; step < 12 && !second.state().crashed; ++step)
            world.update(PhysicsWorld::fixedStep);
        require(second.state().crashed && second.debrisCount() > 0,
                "A high-energy strike to the center of the fuselage did not break the aircraft apart");
        require(world.terrain().chunkRevision(Terrain::chunkAt(0,0)) == 0,
                "Midair collision edited the terrain below it");
    }

    void boundedCatchUp()
    {
        entt::registry entities;
        PhysicsWorld physics(entities);
        int before=0,after=0;
        physics.update(3.0f,[&](float) { ++before; },[&] { ++after; });
        require(before==PhysicsWorld::maxStepsPerUpdate && after==before,"A long frame exceeded the physics work budget");
        physics.update(0,[&](float) { ++before; });
        require(before==PhysicsWorld::maxStepsPerUpdate,"Physics retained a catch-up backlog after a stall");
        int normal=0;
        physics.update(1.0f/60,[&](float) { ++normal; });
        require(normal==2,"Physics failed to resume normal fixed steps after a stall");
    }
}

int main()
{
    try
    {
        meshingAndConnectivity(); progressiveDamage(); aerodynamicConsequences(); shapeReplacement(); physicalWingtipContact(); sustainedFlight();
        debrisInheritsAircraftMotion(); fatalDestruction(); aircraftCollisions(); boundedCatchUp();
        std::cout<<"Voxel meshing, structural damage, flight consequences, and mass updates passed\n";
        return EXIT_SUCCESS;
    }
    catch (const std::exception& error) { std::cerr<<error.what()<<'\n'; return EXIT_FAILURE; }
}
