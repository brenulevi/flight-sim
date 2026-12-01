#include <array>
#include <cmath>
#include <cstdlib>
#include <exception>
#include <iostream>
#include <stdexcept>
#include "particles/particle_system.h"

namespace
{
    void require(bool value,const char* message) { if(!value) throw std::runtime_error(message); }
    bool near(float a,float b) { return std::abs(a-b)<0.0001f; }
    void simulation()
    {
        ParticleSystem system(3);
        std::array<ParticleSpawn,5> burst;
        for (int i=0;i<5;++i) { burst[i].position.x=i; burst[i].acceleration={0,0,0}; }
        system.emit(burst);
        require(system.particles().size()==3 && system.particles()[0].position.x==2 && system.particles()[2].position.x==4,
                "Particle overflow did not retain the newest particles");
        auto invalid=burst[0]; invalid.lifetime=0;
        bool rejected=false;
        try { system.emit(invalid); } catch(const std::invalid_argument&) { rejected=true; }
        require(rejected && system.particles().size()==3,"Invalid spawn modified live particles");
        system.clear();
        ParticleSpawn spawn;
        spawn.acceleration={0,0,0}; spawn.velocity={2,0,0}; spawn.delay=0.5f; spawn.lifetime=0.5f;
        system.emit(spawn);
        system.update(0.25f);
        require(near(system.particles()[0].position.x,0),"Delayed particle moved before activation");
        system.update(0.5f);
        require(near(system.particles()[0].position.x,0.5f),"Activation consumed the wrong part of its timestep");
        system.update(0.25f);
        require(system.particles().empty(),"Expired particle remained alive");
        spawn={}; spawn.position={0,2,0}; spawn.acceleration={0,-10,0};
        system.emit(spawn); system.update(0.1f);
        require(near(system.particles()[0].position.y,1.9f) && near(system.particles()[0].velocity.y,-1),
                "Particle acceleration was not integrated");
        system.clear(); spawn={}; spawn.acceleration={0,0,0}; spawn.velocity={10,0,0}; spawn.drag=2;
        system.emit(spawn); system.update(0.5f);
        require(near(system.particles()[0].velocity.x,10*std::exp(-1.0f)),"Particle drag was ignored");
    }
    void collisions()
    {
        ParticleSystem system;
        ParticleSpawn spawn;
        spawn.acceleration={0,0,0}; spawn.position={0,0.2f,0}; spawn.velocity={1,-3,0};
        spawn.collision={true,0.5f,0.5f,0,0.2f};
        system.emit(spawn); system.update(0.1f,[](float,float){return 0;});
        const auto& bounce=system.particles()[0];
        require(near(bounce.position.y,0.1f) && near(bounce.velocity.y,1.5f) && near(bounce.velocity.x,0.5f),
                "Particle bounce or friction is incorrect");
        system.clear(); spawn.position={0.9f,0.2f,0}; spawn.velocity={2,0,0};
        system.emit(spawn); system.update(0.1f,[](float x,float){return x>=1 ? 1.0f : 0.0f;});
        const auto& side=system.particles()[0];
        require(near(side.position.x,0.9f) && near(side.position.y,0.2f) && side.velocity.x<0,
                "Particle climbed a column side instead of bouncing off it");
        system.clear(); spawn.position={0,0.05f,0}; spawn.velocity={0,0,0};
        spawn.collision={true,0,0,0.8f,0.2f};
        system.emit(spawn); system.update(0.1f,[](float,float){return 0;});
        require(system.particles()[0].settled,"Resting particle did not settle");
        system.update(1,[](float,float){return 0;});
        require(system.particles().empty(),"Settled particles stopped aging");
    }
}
int main()
{
    try { simulation(); collisions(); std::cout<<"Particle capacity, delay, lifetime, drag, heightfield collisions, and settling passed\n"; return EXIT_SUCCESS; }
    catch(const std::exception& error) { std::cerr<<error.what()<<'\n'; return EXIT_FAILURE; }
}
