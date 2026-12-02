#include "aircraft_structure.h"
#include "aircraft_blueprint.h"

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

    bool touches(const VoxelGrid& grid, glm::vec3 point)
    {
        if (occupied(grid, point)) return true;
        constexpr std::array directions{glm::vec3{1,0,0}, glm::vec3{-1,0,0}, glm::vec3{0,1,0},
                                        glm::vec3{0,-1,0}, glm::vec3{0,0,1}, glm::vec3{0,0,-1}};
        return std::ranges::any_of(directions, [&](glm::vec3 direction) {
            return occupied(grid, point + direction * grid.cellSize());
        });
    }

    int wingSection(glm::vec3 point)
    {
        constexpr int sections = AircraftIntegrity::sectionsPerWing;
        return std::clamp(static_cast<int>((std::abs(point.x) - 0.55f) / 3.9f * sections), 0, sections - 1);
    }

    // Project surviving columns onto the planform; internal thickness is not lift area.
    std::map<std::pair<int,int>,glm::vec3> planform(const VoxelGrid& grid, bool vertical = false)
    {
        std::map<std::pair<int,int>,glm::vec3> result;
        const auto size=grid.size();
        for (int z=0; z<size.z; ++z) for (int y=0; y<size.y; ++y) for (int x=0; x<size.x; ++x)
        {
            if (!grid.get({x,y,z})) continue;
            const auto p=grid.center({x,y,z});
            result[{static_cast<int>(std::floor((vertical ? p.y : p.x)/grid.cellSize())),static_cast<int>(std::floor(p.z/grid.cellSize()))}]=p;
        }
        return result;
    }
}

AircraftStructure::AircraftStructure(const AircraftBlueprint* blueprint) : original_(AircraftBlueprint::stockParts())
{
    for (std::size_t i = 0; i < original_.size(); ++i)
    {
        if (!original_[i].count()) throw std::runtime_error("Aircraft voxelization produced an empty part");
        densities_[i] = masses[i] / (original_[i].count() * std::pow(AirplaneMesh::voxelSize, 3));
    }
    wingAreaScales_.fill(1.0f);
    if (blueprint)
    {
        authored_ = true;
        layout_ = blueprint->layout();
        const auto stock = original_;
        for (std::size_t part = 0; part < original_.size(); ++part)
            original_[part] = blueprint->part(part);
        for (std::size_t i = 0; i < layout_.hinges.size(); ++i)
        {
            if (const auto& hinge = layout_.hinges[i])
                pivots_[i + 3] = 0.5f * (mountPoint(hinge->first) + mountPoint(hinge->last));
            const bool vertical = i == 3;
            controlAreaScales_[i] = static_cast<float>(planform(original_[i + 3], vertical).size()) /
                                   planform(stock[i + 3], vertical).size();
        }
        for (std::size_t side = 0; side < 2; ++side)
        {
            constexpr int sections = AircraftIntegrity::sectionsPerWing;
            auto stockWing = planform(stock[side + 1]);
            stockWing.merge(planform(stock[side + 3]));
            auto edited = planform(original_[side + 1]);
            edited.merge(planform(original_[side + 3]));
            std::array<int, sections> stockColumns{}, editedColumns{};
            for (const auto& [column, point] : stockWing) ++stockColumns[wingSection(point)];
            for (const auto& [column, point] : edited) ++editedColumns[wingSection(point)];
            for (int i = 0; i < sections; ++i)
                wingAreaScales_[side * sections + i] =
                    static_cast<float>(editedColumns[i]) / std::max(1, stockColumns[i]);
        }
    }
    parts_ = original_;
    originalMass_ = blueprint ? mass() : Aircraft::mass;
    damageMaskSize_ = (count() + 7) / 8;
}

glm::vec3 AircraftStructure::mountPoint(AircraftAttachment mount) const
{
    return original_[mount.part].center(mount.cell);
}

glm::quat AircraftStructure::controlRotation(std::size_t part, const ControlSurfaces& controls) const
{
    if (part < 3) return {1, 0, 0, 0};
    const std::array deflections{controls.aileron, -controls.aileron, -controls.elevator, -controls.rudder};
    auto angle = deflections[part - 3];
    auto axis = part == 6 ? glm::vec3{0, 1, 0} : glm::vec3{1, 0, 0};
    if (const auto& hinge = layout_.hinges[part - 3])
    {
        axis = glm::normalize(mountPoint(hinge->last) - mountPoint(hinge->first));
        if (hinge->reversed) angle = -angle;
    }
    return glm::angleAxis(angle, axis);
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
            if (i == 0)
            {
                if (layout_.seat) return glm::distance(p, mountPoint(*layout_.seat)) < 0.01f;
                return std::abs(p.x)<0.25f && std::abs(p.y)<0.3f && p.z>-0.7f && p.z<0.3f;
            }
            if (i<=2)
            {
                auto root=p; root.x=std::copysign(0.45f,p.x);
                return (std::abs(p.x)<0.71f && occupied(parts_[0],root)) || (authored_ && touches(parts_[0], p));
            }
            if (const auto& hinge = layout_.hinges[i - 3])
            {
                const auto first = mountPoint(hinge->first);
                const auto axis = mountPoint(hinge->last) - first;
                const auto nearest = first + axis * std::clamp(glm::dot(p - first, axis) / glm::dot(axis, axis), 0.0f, 1.0f);
                const auto& parent = parts_[hinge->first.part];
                return glm::distance(p, nearest) <= parent.cellSize() * 1.8f && occupied(parent, nearest);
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
    for (std::size_t i=0; i<parts_.size(); ++i)
        result += partMass(i);
    return result;
}

float AircraftStructure::partMass(std::size_t part) const
{
    return densities_.at(part) * std::pow(parts_.at(part).cellSize(), 3) * parts_[part].count();
}

bool AircraftStructure::fatalDamage() const
{
    return (layout_.seat && !parts_[0].get(layout_.seat->cell)) ||
           parts_[0].count() < original_[0].count() * fatalAirframeFraction ||
           mass() < originalMass_ * fatalMassFraction;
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
    const auto surviving = [&](std::size_t part) {
        const auto initial = original_[part].count();
        return initial ? static_cast<float>(parts_[part].count()) / initial : 0.0f;
    };
    integrity.airframe = surviving(0);
    integrity.engine = layout_.useStockEquipment ? regionFraction(parts_[0], original_[0], -4, -2.4f) : 0.0f;
    aircraft.engineKind = layout_.engineKind;
    const auto attached = [&](AircraftAttachment mount) { return parts_[mount.part].get(mount.cell) != 0; };
    if (const auto& engine = layout_.engine)
    {
        integrity.engine = attached(*engine) ? 1.0f : 0.0f;
        aircraft.thrustMount = mountPoint(*engine);
        aircraft.thrustDirection = layout_.thrustDirection;
    }
    aircraft.steerableGear = layout_.steerableGear;
    aircraft.installedGear = layout_.useStockEquipment ? LandingGear::allWheels : 0u;
    aircraft.standardGear = LandingGear::stockStandardWheels;
    for (std::size_t i = 0; i < layout_.gear.size(); ++i)
        if (const auto& wheel = layout_.gear[i])
        {
            aircraft.installedGear |= 1u << i;
            aircraft.standardGear |= 1u << i;
            aircraft.gearHubs[i] = mountPoint(*wheel) - glm::vec3{0, LandingGear::mountDrop, 0};
            if (!attached(*wheel)) aircraft.failedGear |= 1u << i;
        }
        else if (!layout_.useStockEquipment) aircraft.failedGear |= 1u << i;
    integrity.elevator = surviving(5);
    integrity.rudder = surviving(6);
    for (std::size_t i = 0; i < aircraft.controlScale.size(); ++i)
    {
        const auto hinge = layout_.hinges[i];
        const auto referenceAxis = i == 3 ? glm::vec3{0, 1, 0} : glm::vec3{1, 0, 0};
        const float alignment = hinge ? (hinge->reversed ? -1.0f : 1.0f) * glm::dot(referenceAxis,
            glm::normalize(mountPoint(hinge->last) - mountPoint(hinge->first))) : 1.0f;
        aircraft.controlScale[i] = alignment * controlAreaScales_[i];
    }
    integrity.referenceWingCenter=glm::vec3{0};
    for (int side=0; side<2; ++side)
    {
        integrity.ailerons[side] = surviving(side + 3);
        auto baseline=planform(original_[side+1]), remaining=planform(parts_[side+1]);
        baseline.merge(planform(original_[side+3])); remaining.merge(planform(parts_[side+3]));
        for (int section=0; section<AircraftIntegrity::sectionsPerWing; ++section)
        {
            int total=0, alive=0;
            glm::vec3 centroid{0};
            glm::vec3 baselineCentroid{0};
            for (const auto& [cell,p] : baseline) if (wingSection(p) == section) { ++total; baselineCentroid+=p; }
            for (const auto& [cell,p] : remaining) if (wingSection(p) == section) { ++alive; centroid+=p; }
            auto& strip=integrity.wings[side*AircraftIntegrity::sectionsPerWing+section];
            strip.areaScale = wingAreaScales_[side * AircraftIntegrity::sectionsPerWing + section];
            strip.fraction=total ? std::min(1.0f,static_cast<float>(alive)/total) : 0;
            if (alive) strip.center=centroid/static_cast<float>(alive);
            if (total) integrity.referenceWingCenter+=baselineCentroid/static_cast<float>(total*integrity.wings.size());
        }
    }
    integrity.referenceWingCenter.x = 0;
    // A missing engine still allows a glide. Loss of the central airframe ends pilot control.
    aircraft.crashed=fatalDamage();
    if (aircraft.crashed) aircraft.throttle=aircraft.enginePower=0;
}
