#include "aircraft_debris.h"

#include <algorithm>
#include <cmath>
#include <glm/geometric.hpp>
#include "terrain/terrain.h"

AircraftDebris::AircraftDebris() : system_(std::make_shared<ParticleSystem>(capacity)) {}

void AircraftDebris::clear() { system_->clear(); heights_.clear(); }

void AircraftDebris::emit(std::span<const AircraftVoxel> voxels, const BodyState& body,
                          const StaticImpact& impact, std::span<const glm::quat> rotations,
                          std::span<const glm::vec3> pivots, bool terrainContact)
{
    constexpr float restitution = 0.015f;
    heights_.clear();
    std::vector<ParticleSpawn> burst;
    burst.reserve(std::min(voxels.size(),capacity));
    std::uint32_t random=42617;
    const auto sample=[&random]() {
        random ^= random<<13; random ^= random>>17; random ^= random<<5;
        return (random & 0xffffu)/65535.0f;
    };
    const float energy=std::clamp(impact.closingSpeed/65.0f,0.25f,2.0f);
    const auto centerOfMassOffset=body.transform.rotation*body.centerOfMass;
    for (const auto& voxel : voxels.first(std::min(voxels.size(),capacity)))
    {
        const bool moving=voxel.part<rotations.size() && voxel.part<pivots.size();
        const auto hinge=moving ? pivots[voxel.part] : glm::vec3{0};
        const auto local=moving ? hinge+rotations[voxel.part]*(voxel.center-hinge) : voxel.center;
        const auto worldOffset=body.transform.rotation*local;
        const auto world=body.transform.position+worldOffset;
        const auto arm=worldOffset-centerOfMassOffset;
        auto velocity=body.linearVelocity+glm::cross(body.angularVelocity,arm);
        if (terrainContact)
        {
            // Keep the motion along the contact plane and absorb nearly all of the impact into it.
            const float incoming=std::min(0.0f,glm::dot(velocity,impact.normal));
            velocity-=impact.normal*((1.0f+restitution)*incoming);
        }
        else
        {
            const auto jitter=glm::vec3{sample()*2-1,sample()*2-1,sample()*2-1};
            const auto offset=world-impact.point;
            const auto radial=offset-impact.normal*glm::dot(offset,impact.normal);
            const auto direction=radial/std::max(1.0f,glm::length(radial));
            velocity+=impact.normal*(4+sample()*7)*energy+direction*(3+sample()*9)*energy+jitter*(2*energy);
        }
        ParticleSpawn particle;
        particle.position=world+impact.normal*0.08f;
        particle.velocity=velocity;
        particle.color={AirplaneMesh::voxelColors()[voxel.material],1};
        particle.radius=particle.endRadius=AirplaneMesh::voxelSize*0.5f;
        particle.lifetime=5+sample()*3;
        particle.fadeOutFraction=0.75f;
        particle.drag=0.12f;
        particle.seed=sample()*91;
        particle.shape=ParticleShape::Voxel;
        particle.collision={true,restitution,0.65f,0.9f,0.2f};
        burst.push_back(particle);
    }
    system_->emit(burst);
}

void AircraftDebris::step(float seconds, const Terrain& terrain)
{
    if (system_->particles().empty()) return;
    // Once per rendered frame, not per Jolt substep. Cache terrain heights on the
    // destruction lattice so thousands of nearby voxels do not repeat noise queries.
    system_->update(std::clamp(seconds,0.0f,1.0f/30),[&](float x,float z) {
        const int ix=static_cast<int>(std::floor(x/Terrain::destructionVoxelSize));
        const int iz=static_cast<int>(std::floor(z/Terrain::destructionVoxelSize));
        const auto key=(static_cast<std::uint64_t>(static_cast<std::uint32_t>(ix))<<32)|static_cast<std::uint32_t>(iz);
        const auto found=heights_.find(key);
        if (found!=heights_.end()) return found->second;
        const float height=terrain.heightAt((ix+0.5f)*Terrain::destructionVoxelSize,(iz+0.5f)*Terrain::destructionVoxelSize);
        // Bound the cache even if debris is launched across a very large area.
        if (heights_.size()<capacity*2) heights_.emplace(key,height);
        return height;
    });
}
