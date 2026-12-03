#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <stdexcept>

#include "flight/aircraft_bomb.h"
#include "flight/aircraft_weapon.h"
#include "flight/flight_weapon_hud.h"
#include "rendering/perspective_camera.h"
#include "terrain/terrain.h"
#include "ui/ui_canvas.h"
#include "voxel/voxel_grid.h"
#include "world/world.h"

namespace
{
    void require(bool condition, const char* message) { if (!condition) throw std::runtime_error(message); }
    void near(glm::vec3 a, glm::vec3 b, float tolerance, const char* message) { require(glm::distance(a,b)<tolerance,message); }

    void dropAndLead()
    {
        const auto& weapon = aircraftWeapon;
        near(Ballistics::position({0,1000,0},{0,0,-760},2),{0,980.38f,-1520},0.001f,"Projectile gravity is incorrect");
        const glm::vec3 origin{20,1200,10}, inherited{35,-2,-70}, target{0,1250,-1300}, targetVelocity{80,4,-55};
        const auto solution = Ballistics::intercept(origin,inherited,target,targetVelocity,weapon);
        require(solution.has_value(),"Reachable moving target has no lead solution");
        near(Ballistics::position(origin,inherited+solution->direction*weapon.muzzleSpeed,solution->seconds),
             target+targetVelocity*solution->seconds,0.005f,"Lead solution does not intersect the moving target");
        const auto still = Ballistics::intercept({0,0,0},{0,0,0},{0,0,-1000},{0,0,0},weapon);
        require(still && still->direction.y>0,"Gun solution did not compensate for drop");
        near(Ballistics::position({0,0,0},still->direction*weapon.muzzleSpeed,still->seconds),{0,0,-1000},
             0.005f,"Gun solution did not meet the stationary target");
        const float outOfRange = weapon.muzzleSpeed * (weapon.lifetime + 1);
        require(!Ballistics::intercept({0,0,0},{0,0,0},{0,0,-outOfRange},{0,0,0},weapon),"Out-of-lifetime target retained a solution");
        require(!Ballistics::intercept({0,0,0},{0,0,0},{0,0,-1000},{0,0,-weapon.muzzleSpeed-100},weapon),
                "Faster receding target retained a solution");
        BodyState body{{{0,1000,0}},{30,0,-60},{0,2,0},{0,0,0}};
        near(Ballistics::muzzleVelocity(body, weapon),body.linearVelocity+glm::cross(body.angularVelocity,weapon.muzzleOffset),
             0.0001f,"Muzzle omitted the aircraft's angular velocity");
    }

    void sweptVoxelsAndTerrain()
    {
        VoxelGrid grid({-0.5f,-0.5f,-0.5f},{10,10,10},0.1f);
        grid.set({5,5,5},1);
        const auto hit = grid.trace({0.05f,0.05f,100},{0.05f,0.05f,-100});
        require(hit && hit->normal.z>0.9f && std::abs(hit->fraction-0.4995f)<0.00001f,"Fast projectile skipped a 10 cm voxel");
        grid.set({5,5,5},0);
        require(!grid.trace({0.05f,0.05f,100},{0.05f,0.05f,-100}),"Destroyed voxel still blocked a projectile");
        grid.set({0,0,0},1);
        const auto negative = grid.trace({-10,-0.45f,-0.45f},{10,-0.45f,-0.45f});
        require(negative && negative->normal.x<-0.9f,"Negative-coordinate voxel trace failed");
        require(!grid.trace({-10,1,0},{10,1,0}),"Trace outside the grid hit its bounding box");
        require(grid.trace({-0.45f,-0.45f,-0.45f},{-0.45f,-0.45f,-0.45f}).has_value(),"Stationary trace inside a solid voxel failed");

        Terrain terrain{42617u};
        const float x=-0.25f,z=127.75f,top=terrain.heightAt(x,z);
        const glm::vec3 start{x,top+100,z}, end{x,top-10,z};
        const auto ground = terrain.trace(start,end);
        require(ground && ground->normal.y>0.9f,"Terrain sweep skipped the surface");
        const auto point = glm::mix(start,end,ground->fraction);
        require(std::abs(point.y-top)<0.001f,"Terrain sweep did not return the first surface");
        const auto edits = terrain.carveBullet(point,ground->normal,0.46f);
        require(!edits.empty() && terrain.chunkRevision(Terrain::chunkAt(x,z))>0,"Bullet cut did not invalidate terrain");
        require(!terrain.solidAt(point-glm::vec3{0,0.25f,0}),"Light bullet failed to remove terrain material");
        const auto deeper = terrain.trace(start,end);
        require(deeper && deeper->fraction>ground->fraction,"Sweep ignored the edited terrain cavity");
        require(terrain.solidAt(point-glm::vec3{0,2,0}),"Light ammunition made a crash-sized crater");
        const auto mesh = terrain.buildChunk(Terrain::chunkAt(x,z));
        require(mesh.revision==terrain.chunkRevision(mesh.coord),"Edited terrain mesh has an old revision");
    }

    void bombPredictionAndCrater()
    {
        const glm::vec3 mount{1.6f, -0.2f, 0.1f};
        Terrain terrain{42617u};
        const float top = terrain.heightAt(25.0f, 25.0f);
        const BodyState body{{{25.0f, top + 110.0f, 25.0f}}, {8, 0, -35}, {0, 1, 0}, {0.2f, 0, 0}};
        AircraftBomb bomb(BombType::heavy, mount, body);
        near(bomb.velocity(), body.linearVelocity + glm::cross(body.angularVelocity, mount + bombOffset - body.centerOfMass),
             0.001f, "Bomb did not inherit the velocity of its mount");
        const auto predicted = bomb.predict(terrain);
        require(predicted.has_value(), "Bomb did not predict an impact");
        std::optional<BombImpact> actual;
        while (!actual && !bomb.expired()) actual = bomb.step(terrain);
        require(actual && actual->seconds == predicted->seconds && actual->point == predicted->point,
                "Bomb missed its predicted point and time of impact");

        std::size_t previous = 0;
        for (const auto type : {BombType::light, BombType::medium, BombType::heavy})
        {
            Terrain edited{42617u, true};
            const auto chunks = edited.carveBlast(actual->point, actual->normal, bombPreset(type).craterRadius);
            require(!chunks.empty() && edited.recordedEdits().size() > previous, "Bomb types did not produce distinct voxel craters");
            require(!edited.solidAt(actual->point - actual->normal * 0.4f), "Bomb did not clear the impact surface");
            previous = edited.recordedEdits().size();
            const auto revised = AircraftBomb(type, mount, body).predict(edited);
            require(revised && revised->seconds > predicted->seconds, "Bomb prediction did not account for the crater");
        }
    }

    void gunSimulation()
    {
        auto definition = aircraftWeapon;
        definition.muzzleSpeed = 760;
        definition.projectileMass = 0.010f;
        definition.roundsPerSecond = 15;
        definition.ammunition = 600;
        ProjectileWeapon gun(definition);
        BodyState body{{{0,1000,0}},{10,0,-60},{0,0,0}};
        const auto own = static_cast<entt::entity>(1);
        const auto empty = [](glm::vec3,glm::vec3,entt::entity) -> std::optional<ProjectileHit> { return std::nullopt; };
        const auto noImpact = [](const ProjectileHit&,glm::vec3,const WeaponDefinition&) {};
        gun.setTrigger(true);
        gun.step(0,body,own,true,empty,noImpact);
        require(gun.ammunition()==600,"Gun consumed ammo without a physics step");
        gun.step(PhysicsWorld::fixedStep,body,own,false,empty,noImpact);
        require(gun.ammunition()==600,"Disabled gun fired");
        for (int i=0; i<120; ++i) gun.step(PhysicsWorld::fixedStep,body,own,true,empty,noImpact);
        require(gun.ammunition()==585 && gun.projectiles().size()==15,"Gun cadence is not 900 RPM");
        const auto& first = gun.projectiles().front();
        near(first.position,Ballistics::position(Ballistics::muzzlePosition(body, gun.definition()),{10,0,-820},1),0.015f,
             "Projectile does not inherit aircraft velocity or integrate gravity correctly");
        gun.setTrigger(false);
        for (int i=0; i<500; ++i) gun.step(PhysicsWorld::fixedStep,body,own,true,empty,noImpact);
        require(gun.projectiles().empty(),"Expired projectiles leaked");
        gun.reset();
        int impacts=0;
        const auto target = static_cast<entt::entity>(2);
        const auto wall = [&](glm::vec3 a,glm::vec3 b,entt::entity owner) -> std::optional<ProjectileHit> {
            require(owner==own,"Projectile lost its shooter exclusion");
            if (a.z>=-50 && b.z<=-50)
            {
                const float fraction=(-50-a.z)/(b.z-a.z);
                return ProjectileHit{fraction,glm::mix(a,b,fraction),{0,0,1},target};
            }
            return std::nullopt;
        };
        const auto impact = [&](const ProjectileHit& hit,glm::vec3 velocity,const WeaponDefinition& weapon) {
            ++impacts;
            require(hit.entity==target && 0.5f*weapon.projectileMass*glm::dot(velocity,velocity)>3000,
                    "Impact lost its target or kinetic energy");
        };
        gun.setTrigger(true);
        gun.step(PhysicsWorld::fixedStep,body,own,true,wall,impact);
        gun.setTrigger(false);
        for (int i=0; i<20; ++i) gun.step(PhysicsWorld::fixedStep,body,own,true,wall,impact);
        require(impacts==1 && gun.projectiles().empty() && gun.hitFeedback()>0,"Swept hit did not stop the round or show feedback");
        gun.reset(); gun.setTrigger(true);
        for (int i=0; i<600*8+16; ++i) gun.step(PhysicsWorld::fixedStep,body,own,true,empty,noImpact);
        require(gun.ammunition()==0,"Gun did not stop at empty ammunition");
        const auto remaining = gun.projectiles().size();
        gun.step(PhysicsWorld::fixedStep,body,own,true,empty,noImpact);
        require(gun.ammunition()==0 && gun.projectiles().size()<=remaining,"Empty gun spawned ammunition");
        gun.reset();
        require(gun.ammunition()==600 && gun.projectiles().empty() && gun.particles()->particles().empty(),"Rearm did not clear gun state");
    }

    void gunReload()
    {
        auto definition = aircraftWeapon;
        definition.ammunition = 4;
        ProjectileWeapon gun(definition);
        const BodyState shooter{{{0,1000,0}},{0,0,0},{0,0,0}};
        const auto step = [&](float seconds, bool enabled = true) {
            gun.step(seconds, shooter, entt::null, enabled,
                     [](glm::vec3, glm::vec3, entt::entity) { return std::nullopt; },
                     [](const ProjectileHit&, glm::vec3, const WeaponDefinition&) {});
        };
        gun.requestReload();
        require(!gun.reloadProgress(), "Full gun started a reload");
        gun.setTrigger(true);
        step(PhysicsWorld::fixedStep);
        gun.requestReload();
        require(gun.reloadProgress() == 0.0f && gun.ammunition() == 3, "Reload did not start with the existing ammunition");
        step(ProjectileWeapon::reloadSeconds / 2);
        require(gun.reloadProgress() == 0.5f && gun.ammunition() == 3 &&
                gun.projectiles().size() == 1 && gun.projectiles().front().age > 1,
                "Reload did not pause firing or preserve rounds already in flight");
        gun.requestReload();
        step(ProjectileWeapon::reloadSeconds / 2);
        require(!gun.reloadProgress() && gun.ammunition() == 4, "Repeated input delayed reload completion");
        step(PhysicsWorld::fixedStep);
        require(gun.ammunition() == 3, "Held trigger did not resume after reloading");
        gun.requestReload();
        step(PhysicsWorld::fixedStep, false);
        require(!gun.reloadProgress() && gun.ammunition() == 3, "Crashed aircraft continued reloading");
    }

    void finiteAmmunition()
    {
        auto definition = aircraftWeapon;
        definition.ammunition = 4;
        definition.carriedRounds = 5;
        ProjectileWeapon gun(definition, false);
        const auto step = [&](float seconds) {
            gun.step(seconds, BodyState{}, entt::null, true,
                     [](glm::vec3, glm::vec3, entt::entity) { return std::nullopt; },
                     [](const ProjectileHit&, glm::vec3, const WeaponDefinition&) {});
        };
        require(gun.ammunition() == 4 && gun.reserveRounds() == 1, "Starting load did not split into magazine and reserve");
        gun.setTrigger(true);
        step(0.1f);
        step(0.1f);
        gun.setTrigger(false);
        gun.requestReload();
        step(ProjectileWeapon::reloadSeconds);
        require(gun.ammunition() == 3 && gun.reserveRounds() == 0, "Reload did not keep loaded rounds or exceeded the reserve");
        gun.requestReload();
        require(!gun.reloadProgress(), "An empty reserve started another reload");
        gun.reset();
        require(gun.ammunition() == 4 && gun.reserveRounds() == 1, "Restart did not restore the finite ammunition load");
    }

    class BoxVehicle final : public VehicleInstance
    {
    public:
        BoxVehicle(entt::registry& entities, PhysicsWorld& physics, glm::vec3 position)
            : entities_(entities), entity_(entities.create())
        {
            entities_.emplace<Transform>(entity_, Transform{position});
            physics.attachBox(entity_, glm::vec3{0.5f}, 100.0f);
            voxels_.set({0, 0, 0}, 1);
        }

        ~BoxVehicle() override { entities_.destroy(entity_); }
        entt::entity entity() const override { return entity_; }
        float projectileRadius() const override { return 1.0f; }

        std::optional<VoxelHit> traceProjectile(glm::vec3 start, glm::vec3 end,
                                               const BodyState& previous, const BodyState& current) const override
        {
            return voxels_.trace(start - previous.transform.position, end - current.transform.position);
        }

        void projectileImpact(glm::vec3, glm::vec3, glm::vec3, float, float cutRadius) override
        {
            receivedCutRadius = cutRadius;
        }

        float receivedCutRadius = 0.0f;

    private:
        entt::registry& entities_;
        entt::entity entity_;
        VoxelGrid voxels_{{-0.5f, -0.5f, -0.5f}, {1, 1, 1}, 1.0f};
    };

    void registeredVehicleWeapons()
    {
        entt::registry entities;
        World world(entities, WorldMode::dedicated);
        auto shooter = std::make_unique<BoxVehicle>(entities, world.physics(), glm::vec3{0, 1500, 0});
        auto target = std::make_unique<BoxVehicle>(entities, world.physics(), glm::vec3{20, 1500, 0});
        const auto shooterId = shooter->entity();
        const auto targetId = target->entity();
        const auto& targetVehicle = *target;
        const WeaponDefinition weapon{
            .name = "TEST",
            .muzzleSpeed = 2400.0f,
            .projectileMass = 1.0f,
            .roundsPerSecond = 1.0f,
            .lifetime = 1.0f,
            .vehicleCutRadius = 0.75f,
            .terrainCutRadius = 0.5f,
            .ammunition = 1,
            .muzzleOffset = {0, 0.25f, 0},
            .muzzleDirection = {1, 0, 0}
        };
        world.addVehicle(std::move(shooter), weapon);
        world.addVehicle(std::move(target));
        require(!world.weapon(targetId), "An unarmed vehicle received a weapon");

        std::optional<WorldSoundEvent> shot;
        world.setSoundSink([&](const WorldSoundEvent& event) {
            if (event.kind == WorldSound::gun) shot = event;
        });
        world.weapon(shooterId)->setTrigger(true);
        world.update(PhysicsWorld::fixedStep);
        require(targetVehicle.receivedCutRadius == weapon.vehicleCutRadius,
                "A registered vehicle did not receive the projectile damage from another vehicle");
        require(shot && shot->source == shooterId, "A registered vehicle did not emit its gun sound");
        near(shot->position, {0, 1500.25f, 0}, 0.001f, "Gun sound ignored the configured muzzle offset");
        world.removeVehicle(targetId);
        require(!entities.valid(targetId), "Removing a registered vehicle did not destroy its entity");
    }

    void aimingHud()
    {
        ProjectileWeapon gun(aircraftWeapon);
        Terrain terrain{42617u};
        BodyState shooter{{{0,1200,0}},{0,0,-60},{0,0,0}};
        BodyState target{{{0,1200,-1000}},{80,0,-50},{0,0,0}};
        PerspectiveCamera camera{glm::radians(64.0f),1,12000};
        camera.lookAt({0,1203,22},{0,1200,-1000});
        FlightWeaponHud hud;
        for (const auto size : {glm::ivec2{800,600},glm::ivec2{1920,1080},glm::ivec2{520,600}})
        {
            const RenderView view{size.x,size.y,camera.projection(static_cast<float>(size.x)/size.y),camera.view(),camera.position()};
            UiCanvas canvas;
            hud.build(canvas,view,gun,shooter,terrain,target);
            require(!canvas.vertices().empty(),"Weapon HUD is empty");
            for (const auto& vertex : canvas.vertices())
                require(std::isfinite(vertex.position.x) && std::isfinite(vertex.position.y) && vertex.position.x>=0 &&
                    vertex.position.x<=canvas.size().x && vertex.position.y>=0 && vertex.position.y<=canvas.size().y,
                    "Weapon HUD escaped the viewport or contains invalid geometry");
            hud.build(canvas,view,gun,shooter,terrain,std::nullopt);
        }
    }
}

int main()
{
    try
    {
        dropAndLead(); sweptVoxelsAndTerrain(); bombPredictionAndCrater(); gunSimulation(); gunReload(); finiteAmmunition(); registeredVehicleWeapons(); aimingHud();
        std::cout<<"Ballistic drop, moving intercept, voxel sweeps, terrain cuts, cadence, ammo, and aiming HUD passed\n";
        return EXIT_SUCCESS;
    }
    catch (const std::exception& error) { std::cerr<<error.what()<<'\n'; return EXIT_FAILURE; }
}
