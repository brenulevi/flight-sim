#include "aircraft_structure.h"

#include <algorithm>
#include <cmath>
#include <map>
#include <stdexcept>

namespace
{
    constexpr std::array<float,7> masses{865,65,65,20,20,10,5};

    bool occupied(const VoxelGrid& grid, glm::vec3 point)
    {
        return grid.get(glm::ivec3{glm::floor((point-grid.origin())/grid.cellSize())}) != 0;
    }

    float regionFraction(const VoxelGrid& now, const VoxelGrid& original, float firstZ, float lastZ)
    {
        int remaining=0, baseline=0;
        const auto size=original.size();
        for (int z=0; z<size.z; ++z) for (int y=0; y<size.y; ++y) for (int x=0; x<size.x; ++x)
        {
            const glm::ivec3 p{x,y,z};
            const auto point=original.center(p);
            if (point.z<firstZ || point.z>lastZ) continue;
            baseline+=original.get(p)!=0;
            remaining+=now.get(p)!=0;
        }
        return baseline ? static_cast<float>(remaining)/baseline : 0;
    }

    // Project surviving columns onto the planform; internal thickness is not lift area.
    std::map<std::pair<int,int>,glm::vec3> planform(const VoxelGrid& grid)
    {
        std::map<std::pair<int,int>,glm::vec3> result;
        const auto size=grid.size();
        for (int z=0; z<size.z; ++z) for (int y=0; y<size.y; ++y) for (int x=0; x<size.x; ++x)
        {
            if (!grid.get({x,y,z})) continue;
            const auto p=grid.center({x,y,z});
            result[{static_cast<int>(std::floor(p.x/grid.cellSize())),static_cast<int>(std::floor(p.z/grid.cellSize()))}]=p;
        }
        return result;
    }
}

AircraftStructure::AircraftStructure() : original_(AirplaneMesh::voxelParts()), parts_(original_)
{
    damageMaskSize_ = (count() + 7) / 8;
    for (std::size_t i=0; i<parts_.size(); ++i)
    {
        if (!original_[i].count()) throw std::runtime_error("Aircraft voxelization produced an empty part");
        densities_[i]=masses[i]/(original_[i].count()*std::pow(AirplaneMesh::voxelSize,3));
    }
}

void AircraftStructure::reset() { parts_=original_; }

namespace
{
    void forOriginalVoxels(const std::array<VoxelGrid, 7>& original, const auto& visit)
    {
        std::size_t index = 0;
        for (std::size_t part = 0; part < original.size(); ++part)
        {
            const auto& grid = original[part];
            const auto size = grid.size();
            for (int z = 0; z < size.z; ++z)
                for (int y = 0; y < size.y; ++y)
                    for (int x = 0; x < size.x; ++x)
                    {
                        const glm::ivec3 cell{x,y,z};
                        if (grid.get(cell)) visit(part, cell, index++);
                    }
        }
    }

    std::uint8_t voxelBit(std::size_t index) { return static_cast<std::uint8_t>(1u << (index % 8)); }
}

std::vector<std::uint8_t> AircraftStructure::damageMask() const
{
    std::vector<std::uint8_t> mask(damageMaskSize_);
    forOriginalVoxels(original_, [&](std::size_t part, glm::ivec3 cell, std::size_t index) {
        if (!parts_[part].get(cell)) mask[index / 8] |= voxelBit(index);
    });
    return mask;
}

bool AircraftStructure::applyDamageMask(std::span<const std::uint8_t> mask, std::vector<AircraftVoxel>& chips)
{
    if (mask.size() != damageMaskSize_) return false;
    forOriginalVoxels(original_, [&](std::size_t part, glm::ivec3 cell, std::size_t index) {
        auto& grid = parts_[part];
        if ((mask[index / 8] & voxelBit(index)) == 0) return;
        if (const auto material = grid.get(cell))
        {
            chips.push_back({grid.center(cell), material, part});
            grid.set(cell, 0);
        }
    });
    return true;
}

std::size_t AircraftStructure::cutSphere(const std::array<glm::vec3,7>& points, float radius)
{
    std::size_t removed=0;
    for (std::size_t i=0; i<parts_.size(); ++i) removed+=parts_[i].cutSphere(points[i],radius);
    return removed;
}

bool AircraftStructure::cut(const std::array<glm::vec3,7>& points, float radius, std::vector<AircraftFragment>& fragments)
{
    if (!cutSphere(points,radius)) return false;
    auto separated=separate();
    fragments.insert(fragments.end(),std::make_move_iterator(separated.begin()),std::make_move_iterator(separated.end()));
    return true;
}

bool AircraftStructure::remove(std::size_t part, glm::ivec3 cell)
{
    auto& grid=parts_.at(part);
    if (!grid.get(cell)) return false;
    grid.set(cell,0);
    return true;
}

std::vector<AircraftFragment> AircraftStructure::separate()
{
    std::vector<AircraftFragment> fragments;
    for (std::size_t i=0; i<parts_.size(); ++i)
    {
        auto separated=parts_[i].detach([&](glm::vec3 p) {
            if (i==0) return std::abs(p.x)<0.25f && std::abs(p.y)<0.3f && p.z>-0.7f && p.z<0.3f;
            if (i<=2)
            {
                auto root=p; root.x=std::copysign(0.45f,p.x);
                return std::abs(p.x)<0.71f && occupied(parts_[0],root);
            }
            if (i<=4)
            {
                const auto& wing=parts_[i-2];
                return occupied(wing,{p.x,-0.15f,AirplaneMesh::wingHinge-0.08f});
            }
            if (i==5) return occupied(parts_[0],{p.x,0.15f,AirplaneMesh::tailHinge-0.08f});
            return occupied(parts_[0],{0,p.y,AirplaneMesh::finHinge-0.08f});
        });
        for (auto& grid : separated) fragments.push_back({std::move(grid),densities_[i],i});
    }
    return fragments;
}

float AircraftStructure::crushForce(std::size_t part, glm::vec3 center)
{
    // Load per 0.1 m voxel cross-section while crushing. Calibrated so a straight
    // dive absorbs roughly: engine bay ~0.6 MJ, cabin and tail cone ~0.9 MJ.
    // About 55 m/s therefore consumes the whole airframe; 30 m/s stops in the engine bay.
    if (part==0) return center.z<-2.4f ? 4000.0f : 1800.0f;
    if (part<=2) return 900.0f;
    return 500.0f;
}

std::vector<StructuralVoxel> AircraftStructure::voxels() const
{
    std::vector<StructuralVoxel> result;
    result.reserve(count());
    for (std::size_t i=0; i<parts_.size(); ++i)
    {
        const auto& grid=parts_[i];
        const auto size=grid.size();
        for (int z=0; z<size.z; ++z) for (int y=0; y<size.y; ++y) for (int x=0; x<size.x; ++x)
        {
            const glm::ivec3 cell{x,y,z};
            if (const auto material=grid.get(cell))
            {
                const auto center=grid.center(cell);
                result.push_back({center,cell,static_cast<std::uint8_t>(i),material,crushForce(i,center)});
            }
        }
    }
    return result;
}

std::size_t AircraftStructure::count() const
{
    std::size_t total=0;
    for (const auto& grid : parts_) total+=grid.count();
    return total;
}

float AircraftStructure::mass() const
{
    float result=0;
    for (std::size_t i=0; i<parts_.size(); ++i) result+=masses[i]*static_cast<float>(parts_[i].count())/original_[i].count();
    return result;
}

bool AircraftStructure::fatalDamage() const
{
    return parts_[0].count() < original_[0].count() * fatalAirframeFraction ||
           mass() < Aircraft::mass * fatalMassFraction;
}

std::vector<AircraftVoxel> AircraftStructure::obliterate()
{
    std::size_t total = 0;
    for (const auto& grid : parts_) total += grid.count();
    std::vector<AircraftVoxel> result;
    result.reserve(total);
    for (std::size_t i = 0; i < parts_.size(); ++i)
    {
        auto& grid = parts_[i];
        const auto size = grid.size();
        for (int z = 0; z < size.z; ++z) for (int y = 0; y < size.y; ++y) for (int x = 0; x < size.x; ++x)
        {
            const glm::ivec3 p{x,y,z};
            if (const auto material = grid.get(p)) result.push_back({grid.center(p), material, i});
        }
        grid.clear();
    }
    return result;
}

std::vector<BoxCollider> AircraftStructure::colliders() const
{
    std::vector<BoxCollider> result;
    for (std::size_t i=0; i<parts_.size(); ++i)
    {
        auto boxes=parts_[i].boxes(densities_[i]);
        result.insert(result.end(),boxes.begin(),boxes.end());
    }
    return result;
}

void AircraftStructure::updateAircraft(Aircraft& aircraft) const
{
    aircraft.currentMass=std::max(0.1f,mass());
    auto& integrity=aircraft.integrity;
    integrity.airframe=static_cast<float>(parts_[0].count())/original_[0].count();
    integrity.engine=regionFraction(parts_[0],original_[0],-4,-2.4f);
    integrity.elevator=static_cast<float>(parts_[5].count())/original_[5].count();
    integrity.rudder=static_cast<float>(parts_[6].count())/original_[6].count();
    integrity.referenceWingCenter=glm::vec3{0};
    for (int side=0; side<2; ++side)
    {
        integrity.ailerons[side]=static_cast<float>(parts_[side+3].count())/original_[side+3].count();
        auto baseline=planform(original_[side+1]), remaining=planform(parts_[side+1]);
        baseline.merge(planform(original_[side+3])); remaining.merge(planform(parts_[side+3]));
        for (int section=0; section<AircraftIntegrity::sectionsPerWing; ++section)
        {
            int total=0, alive=0;
            glm::vec3 centroid{0};
            glm::vec3 baselineCentroid{0};
            const auto inSection=[section](glm::vec3 p) {
                const int strip=std::clamp(static_cast<int>((std::abs(p.x)-0.55f)/3.9f*AircraftIntegrity::sectionsPerWing),0,AircraftIntegrity::sectionsPerWing-1);
                return strip==section;
            };
            for (const auto& [cell,p] : baseline) if (inSection(p)) { ++total; baselineCentroid+=p; }
            for (const auto& [cell,p] : remaining) if (inSection(p)) { ++alive; centroid+=p; }
            auto& strip=integrity.wings[side*AircraftIntegrity::sectionsPerWing+section];
            strip.fraction=total ? std::min(1.0f,static_cast<float>(alive)/total) : 0;
            if (alive) strip.center=centroid/static_cast<float>(alive);
            if (total) integrity.referenceWingCenter+=baselineCentroid/static_cast<float>(total*integrity.wings.size());
        }
    }
    // A missing engine still allows a glide. Loss of the central airframe ends pilot control.
    aircraft.crashed=fatalDamage();
    if (aircraft.crashed) aircraft.throttle=aircraft.enginePower=0;
}
