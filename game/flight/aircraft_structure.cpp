#include "aircraft_structure.h"
#include "aircraft_blueprint.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <glm/geometric.hpp>

namespace
{
    constexpr float cellSize = AircraftBlueprint::cellSize;
    constexpr std::array<glm::ivec3, 6> neighbors{{{1, 0, 0}, {-1, 0, 0}, {0, 1, 0}, {0, -1, 0}, {0, 0, 1}, {0, 0, -1}}};

    glm::ivec3 cellIn(const VoxelGrid& grid, glm::vec3 point)
    {
        return glm::ivec3(glm::floor((point - grid.origin()) / grid.cellSize()));
    }

    bool occupied(const VoxelGrid& grid, glm::vec3 point)
    {
        return grid.get(cellIn(grid, point)) != 0;
    }

    template <class Visit>
    void forVoxels(const VoxelGrid& grid, Visit&& visit)
    {
        const auto size = grid.size();
        for (int z = 0; z < size.z; ++z)
            for (int y = 0; y < size.y; ++y)
                for (int x = 0; x < size.x; ++x)
                {
                    const glm::ivec3 cell{x, y, z};
                    if (const auto material = grid.get(cell)) visit(cell, material);
                }
    }

    // Lifting area per side of the main wing (cambered strips), or of every horizontal surface.
    std::array<float, 2> wingAreas(const AeroModel& model, bool cambered)
    {
        std::array<float, 2> result{};
        for (const auto& strip : model.strips)
            if (strip.side < 2 && (!cambered || strip.zeroLift > 0)) result[strip.side] += strip.area;
        return result;
    }

    std::optional<glm::ivec3> largestComponent(const VoxelGrid& grid)
    {
        const auto size = grid.size();
        std::vector<bool> visited(static_cast<std::size_t>(size.x) * size.y * size.z);
        const auto index = [&](glm::ivec3 p) { return (static_cast<std::size_t>(p.z) * size.y + p.y) * size.x + p.x; };
        std::optional<glm::ivec3> best;
        std::size_t bestCount = 0;
        forVoxels(grid, [&](glm::ivec3 start, std::uint8_t) {
            if (visited[index(start)]) return;
            std::vector<glm::ivec3> queue{start};
            visited[index(start)] = true;
            for (std::size_t head = 0; head < queue.size(); ++head)
                for (const auto step : neighbors)
                {
                    const auto next = queue[head] + step;
                    if (grid.get(next) && !visited[index(next)])
                    {
                        visited[index(next)] = true;
                        queue.push_back(next);
                    }
                }
            if (queue.size() > bestCount)
            {
                bestCount = queue.size();
                best = start;
            }
        });
        return best;
    }

}

const std::array<float, 256>& voxelDensities()
{
    static const auto table = [] {
        std::array<float, 256> result{};
        for (std::size_t i = 1; i < result.size(); ++i)
            result[i] = voxelInfo(static_cast<std::uint8_t>(i)).mass / (cellSize * cellSize * cellSize);
        return result;
    }();
    return table;
}

const AeroModel& AeroModel::stock()
{
    static const AeroModel model = AircraftStructure().aeroModel();
    return model;
}

AircraftStructure::AircraftStructure(const AircraftBlueprint* blueprint)
{
    const auto& design = blueprint ? *blueprint : AircraftBlueprint::stock();
    stock_ = design.isStock();
    layout_ = design.layout();
    for (std::size_t i = 0; i < design.partCount(); ++i) original_.push_back(design.part(i));
    parts_ = original_;
    const auto voxels = designVoxels();

    const auto groups = layout_.controls.size();
    pivots_.assign(parts_.size(), glm::vec3{0});
    axes_.assign(parts_.size(), glm::vec3{1, 0, 0});
    rotationSigns_.assign(parts_.size(), 1.0f);
    controls_.resize(groups);
    channels_.resize(groups);
    for (std::size_t g = 0; g < groups; ++g)
    {
        const auto& group = layout_.controls[g];
        const auto fitted = AircraftAnalysis::fitHinge(voxels, static_cast<std::uint8_t>(g + 1), cellSize);
        auto point = fitted.point, axis = fitted.axis;
        if (group.hinge && glm::distance((*group.hinge)[0], (*group.hinge)[1]) > 1e-3f)
        {
            point = 0.5f * ((*group.hinge)[0] + (*group.hinge)[1]);
            axis = glm::normalize((*group.hinge)[1] - (*group.hinge)[0]);
        }
        pivots_[g + 1] = point;
        axes_[g + 1] = axis;
        // Report the hinge beside its surface; any point on the axis rotates the same way.
        auto shown = point;
        if (parts_[g + 1].count()) shown += axis * glm::dot(parts_[g + 1].centroid() - point, axis);
        controls_[g] = {restPoint(g + 1, shown), hingeAxis(g + 1), glm::vec3{0}, glm::vec3{0}, parts_[g + 1].count(), fitted.attached};
        channels_[g].maxDeflection = group.maxDeflection;
    }

    for (const auto& propeller : layout_.propellers)
    {
        const auto mount = design.mountPosition(propeller.cell);
        propellerReports_.push_back({mount, propeller.rotation * propeller.direction});
        propellers_.push_back({mount, frameCell(design.center(propeller.cell))});
    }
    for (const auto& module : layout_.modules)
    {
        const auto size = module.size();
        modules_.push_back({frameCell(design.center(module.cell)), frameCell(design.center(module.cell + size - 1)),
                            static_cast<std::size_t>(size.x * size.y * size.z)});
    }
    for (std::size_t i = 0; i < layout_.wheels.size(); ++i)
        if (const auto hub = design.wheelHub(i)) wheels_.push_back({*hub, frameCell(design.center(layout_.wheels[i].cell))});
    if (const auto seat = design.seat()) seat_ = frameCell(design.center(*seat));
    pilot_ = layout_.pilot();

    // Each control group deflects so that positive deflection adds lift along its surface normal,
    // and its assigned axes take the sign that produces a positive pitch, roll or yaw moment.
    auto model = aeroModel();
    for (std::size_t g = 0; g < groups; ++g)
    {
        glm::vec3 normal{0}, chord{0};
        for (const auto& strip : model.strips)
            if (strip.control == static_cast<int>(g))
            {
                normal += strip.normal * strip.area;
                chord += strip.chord * strip.area;
            }
        normal = glm::length(normal) > 1e-4f ? glm::normalize(normal) : glm::vec3{0, 1, 0};
        chord = glm::length(chord) > 1e-4f ? glm::normalize(chord) : glm::vec3{0, 0, -1};
        const auto axis = hingeAxis(g + 1);
        auto arm = parts_[g + 1].count() ? restPoint(g + 1, parts_[g + 1].centroid()) - pivots_[g + 1] : -chord;
        arm -= axis * glm::dot(arm, axis);
        if (glm::length(arm) < 0.05f) arm = -chord;
        rotationSigns_[g + 1] = glm::dot(glm::cross(axis, arm), normal) < 0 ? 1.0f : -1.0f;

        std::array<float, AircraftLayout::maxControls> deflections{};
        const auto moment = [&](float deflection) {
            deflections[g] = deflection;
            const float speed = AircraftReport::referenceSpeed;
            const float alpha = glm::radians(2.0f);
            const glm::vec3 velocity{0, -std::sin(alpha) * speed, -std::cos(alpha) * speed};
            return aerodynamicLoads(model, model.centerOfMass, velocity, glm::vec3{0}, 1.225f,
                                    std::span(deflections).first(groups)).torque;
        };
        const auto change = (moment(0.1f) - moment(-0.1f)) / 0.2f;
        const glm::vec3 effect{change.x, -change.z, -change.y};
        const auto& group = layout_.controls[g];
        for (int a = 0; a < 3; ++a)
            if (group.axes[static_cast<std::size_t>(a)])
                channels_[g].mix[a] = (effect[a] < 0 ? -1.0f : 1.0f) * (group.inverted ? -1.0f : 1.0f);
        controls_[g].effect = effect;
        controls_[g].mix = channels_[g].mix;
    }
    model.controls = channels_;
    for (std::size_t i = 0; i < propellerReports_.size(); ++i)
    {
        propellerReports_[i].staticThrust = engineThrust(model.engines[i], 0.0f, 1.0f);
        propellerReports_[i].power = model.engines[i].rating * stockEnginePower;
    }
    camberedWings_ = std::ranges::any_of(model.strips, [](const AeroStrip& strip) { return strip.side < 2 && strip.zeroLift > 0; });
    intactWingArea_ = wingAreas(model, camberedWings_);
    intactReferenceArea_ = model.referenceArea;
    originalMass_ = mass();
    originalAirframe_ = parts_[0].count();
    damageMaskSize_ = (count() + 7) / 8;
}

glm::ivec3 AircraftStructure::frameCell(glm::vec3 point) const
{
    return cellIn(parts_[0], point);
}

bool AircraftStructure::propellerAttached(std::size_t propeller) const
{
    return parts_[0].get(propellers_[propeller].cell) != 0;
}

float AircraftStructure::moduleHealth(std::size_t module) const
{
    const auto& design = modules_.at(module);
    const auto type = moduleBlockType(layout_.modules[module].kind());
    std::size_t alive = 0;
    for (int z = design.low.z; z <= design.high.z; ++z)
        for (int y = design.low.y; y <= design.high.y; ++y)
            for (int x = design.low.x; x <= design.high.x; ++x)
                if (const auto material = parts_[0].get({x, y, z}); material && voxelBlock(material) == type) ++alive;
    return design.cells ? static_cast<float>(alive) / static_cast<float>(design.cells) : 0.0f;
}

float AircraftStructure::enginePower() const
{
    float power = 0;
    for (std::size_t i = 0; i < modules_.size(); ++i)
        if (layout_.modules[i].kind() == ModuleKind::engine) power += layout_.modules[i].info().value * moduleHealth(i);
    return power;
}

std::optional<std::size_t> AircraftStructure::moduleAt(const AircraftVoxel& voxel) const
{
    if (voxel.part != 0 || !moduleVoxel(voxel.material)) return std::nullopt;
    const auto cell = frameCell(voxel.center);
    for (std::size_t i = 0; i < modules_.size(); ++i)
        if (glm::all(glm::greaterThanEqual(cell, modules_[i].low)) && glm::all(glm::lessThanEqual(cell, modules_[i].high)))
            return i;
    return std::nullopt;
}

glm::vec3 AircraftStructure::moduleCenter(std::size_t module) const
{
    const auto& design = modules_.at(module);
    return 0.5f * (parts_[0].center(design.low) + parts_[0].center(design.high));
}

std::size_t AircraftStructure::kindIndex(std::size_t module) const
{
    std::size_t index = 0;
    for (std::size_t i = 0; i < module; ++i) index += layout_.modules[i].kind() == layout_.modules.at(module).kind();
    return index;
}

std::optional<std::size_t> AircraftStructure::tankIndex(std::size_t module) const
{
    if (module >= layout_.modules.size() || layout_.modules[module].kind() != ModuleKind::fuel) return std::nullopt;
    return kindIndex(module);
}

std::optional<std::size_t> AircraftStructure::boxIndex(std::size_t module) const
{
    if (module >= layout_.modules.size() || layout_.modules[module].kind() != ModuleKind::ammo) return std::nullopt;
    return kindIndex(module);
}

std::optional<std::size_t> AircraftStructure::moduleOfKind(ModuleKind kind, std::size_t nth) const
{
    for (std::size_t i = 0; i < layout_.modules.size(); ++i)
        if (layout_.modules[i].kind() == kind && nth-- == 0) return i;
    return std::nullopt;
}

glm::quat AircraftStructure::restRotation(std::size_t part) const
{
    return part == 0 ? neutralPartRotation : layout_.controls[part - 1].rotation;
}

glm::vec3 AircraftStructure::restPoint(std::size_t part, glm::vec3 point) const
{
    const auto rotation = restRotation(part);
    if (rotation == neutralPartRotation) return point;
    const auto pivot = pivots_[part];
    return pivot + rotation * (point - pivot);
}

glm::quat AircraftStructure::controlRotation(std::size_t part, const ControlSurfaces& commands) const
{
    if (part == 0 || part >= parts_.size()) return {1, 0, 0, 0};
    const auto& channel = channels_[part - 1];
    const float deflection = channel.maxDeflection * std::clamp(glm::dot(channel.mix, commands.axes()), -1.0f, 1.0f);
    return restRotation(part) * glm::angleAxis(deflection * rotationSigns_[part], axes_[part]);
}

std::vector<glm::quat> AircraftStructure::rotations(const ControlSurfaces& commands) const
{
    std::vector<glm::quat> result(parts_.size());
    for (std::size_t i = 0; i < result.size(); ++i) result[i] = controlRotation(i, commands);
    return result;
}

void AircraftStructure::reset() { parts_ = original_; }

namespace
{
    void forOriginalVoxels(const std::vector<VoxelGrid>& original, const auto& visit)
    {
        std::size_t index = 0;
        for (std::size_t part = 0; part < original.size(); ++part)
            forVoxels(original[part], [&](glm::ivec3 cell, std::uint8_t) { visit(part, cell, index++); });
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

std::size_t AircraftStructure::cutSphere(std::span<const glm::vec3> points, float radius)
{
    std::size_t removed = 0;
    for (std::size_t i = 0; i < parts_.size() && i < points.size(); ++i) removed += parts_[i].cutSphere(points[i], radius);
    return removed;
}

bool AircraftStructure::cut(std::span<const glm::vec3> points, float radius, std::vector<AircraftFragment>& fragments)
{
    if (!cutSphere(points, radius)) return false;
    auto separated = separate();
    fragments.insert(fragments.end(), std::make_move_iterator(separated.begin()), std::make_move_iterator(separated.end()));
    return true;
}

bool AircraftStructure::remove(std::size_t part, glm::ivec3 cell)
{
    auto& grid = parts_.at(part);
    if (!grid.get(cell)) return false;
    grid.set(cell, 0);
    return true;
}

std::optional<glm::ivec3> AircraftStructure::anchor() const
{
    if (seat_ && parts_[0].get(*seat_)) return seat_;
    // A wounded pilot still holds the airframe together through the rest of the cockpit;
    // once the whole cockpit is gone, everything comes apart.
    if (pilot_)
    {
        const auto& design = modules_[*pilot_];
        for (int z = design.low.z; z <= design.high.z; ++z)
            for (int y = design.low.y; y <= design.high.y; ++y)
                for (int x = design.low.x; x <= design.high.x; ++x)
                    if (const auto material = parts_[0].get({x, y, z}); material && voxelBlock(material) == BlockType::pilot)
                        return glm::ivec3{x, y, z};
        return std::nullopt;
    }
    return largestComponent(parts_[0]);
}

std::vector<AircraftFragment> AircraftStructure::separate()
{
    std::vector<AircraftFragment> fragments;
    const auto core = anchor();
    const auto corePoint = core ? parts_[0].center(*core) : glm::vec3{0};
    for (std::size_t i = 0; i < parts_.size(); ++i)
    {
        auto separated = parts_[i].detach([&](glm::vec3 p) {
            if (i == 0) return core && glm::distance(p, corePoint) < cellSize * 0.1f;
            // A control surface stays while it touches the surviving airframe.
            const auto& frame = parts_[0];
            return std::ranges::any_of(neighbors, [&](glm::ivec3 step) {
                return occupied(frame, p + glm::vec3{step} * cellSize);
            });
        });
        for (auto& grid : separated) fragments.push_back({std::move(grid), i});
    }
    return fragments;
}

float AircraftStructure::crushForce(std::uint8_t material, bool movable)
{
    // Load per 0.1 m voxel cross-section while crushing. Calibrated so a straight dive
    // absorbs roughly: engine bay ~0.6 MJ, cabin and tail cone ~0.9 MJ.
    return voxelInfo(material).crushForce * (movable ? 0.55f : 1.0f);
}

std::vector<StructuralVoxel> AircraftStructure::voxels() const
{
    std::vector<StructuralVoxel> result;
    result.reserve(count());
    for (std::size_t i = 0; i < parts_.size(); ++i)
        forVoxels(parts_[i], [&](glm::ivec3 cell, std::uint8_t material) {
            const auto center = parts_[i].center(cell);
            result.push_back({center, restPoint(i, center), cell, static_cast<std::uint8_t>(i), material, crushForce(material, i != 0)});
        });
    return result;
}

std::vector<DesignVoxel> AircraftStructure::designVoxels() const
{
    std::vector<DesignVoxel> result;
    for (std::size_t i = 0; i < parts_.size(); ++i)
        forVoxels(parts_[i], [&](glm::ivec3 cell, std::uint8_t material) {
            result.push_back({parts_[i].center(cell), material, static_cast<std::uint8_t>(i)});
        });
    return result;
}

std::size_t AircraftStructure::count() const
{
    std::size_t total = 0;
    for (const auto& grid : parts_) total += grid.count();
    return total;
}

float AircraftStructure::mass() const
{
    float result = 0;
    for (std::size_t i = 0; i < parts_.size(); ++i) result += partMass(i);
    return result;
}

float AircraftStructure::partMass(std::size_t part) const
{
    float result = 0;
    forVoxels(parts_.at(part), [&](glm::ivec3, std::uint8_t material) { result += voxelInfo(material).mass; });
    return result;
}

bool AircraftStructure::fatalDamage() const
{
    // Any hit on the pilot leaves the airplane without one.
    return (pilot_ && moduleHealth(*pilot_) < 1.0f) ||
           parts_[0].count() < originalAirframe_ * fatalAirframeFraction ||
           mass() < originalMass_ * fatalMassFraction;
}

std::vector<AircraftVoxel> AircraftStructure::obliterate()
{
    std::vector<AircraftVoxel> result;
    result.reserve(count());
    for (std::size_t i = 0; i < parts_.size(); ++i)
    {
        auto& grid = parts_[i];
        forVoxels(grid, [&](glm::ivec3 cell, std::uint8_t material) { result.push_back({grid.center(cell), material, i}); });
        grid.clear();
    }
    return result;
}

std::vector<BoxCollider> AircraftStructure::colliders() const
{
    std::vector<BoxCollider> result;
    for (std::size_t i = 0; i < parts_.size(); ++i)
    {
        auto boxes = parts_[i].boxes(voxelDensities());
        const auto rotation = restRotation(i);
        if (rotation != neutralPartRotation)
            for (auto& box : boxes)
            {
                box.center = restPoint(i, box.center);
                box.rotation = rotation;
            }
        result.insert(result.end(), boxes.begin(), boxes.end());
    }
    return result;
}

std::optional<glm::vec3> AircraftStructure::wheelHub(std::size_t wheel) const
{
    const auto& design = wheels_.at(wheel);
    if (!parts_[0].get(design.cell)) return std::nullopt;
    return design.hub;
}

AeroModel AircraftStructure::aeroModel() const
{
    AeroModel model;
    auto voxels = designVoxels();
    if (std::ranges::none_of(layout_.controls, [](const auto& group) { return group.rotation != neutralPartRotation; }))
        AircraftAnalysis::liftingSurfaces(voxels, cellSize, model);
    else
    {
        // Fit strips in the voxel lattice, then orient the separately mounted surfaces.
        std::vector<DesignVoxel> fixed;
        std::vector<std::vector<DesignVoxel>> rotated(parts_.size());
        for (auto& voxel : voxels)
        {
            if (restRotation(voxel.group) == neutralPartRotation) fixed.push_back(voxel);
            else
            {
                rotated[voxel.group].push_back(voxel);
                voxel.center = restPoint(voxel.group, voxel.center);
            }
        }
        AircraftAnalysis::liftingSurfaces(fixed, cellSize, model);
        float left = std::numeric_limits<float>::infinity(), right = -left;
        const auto extendSpan = [&](float x) {
            left = std::min(left, x);
            right = std::max(right, x);
        };
        for (const auto& strip : model.strips)
            if (strip.side < 2) extendSpan(strip.center.x);
        for (std::size_t part = 1; part < rotated.size(); ++part)
        {
            if (rotated[part].empty()) continue;
            AeroModel surface;
            AircraftAnalysis::liftingSurfaces(rotated[part], cellSize, surface);
            const auto rotation = restRotation(part);
            bool horizontal = false;
            for (auto& strip : surface.strips)
            {
                strip.center = restPoint(part, strip.center);
                strip.normal = rotation * strip.normal;
                strip.chord = rotation * strip.chord;
                strip.side = std::abs(strip.normal.y) > 0.5f ? (strip.center.x < 0 ? 0 : 1) : 2;
                horizontal |= strip.side < 2;
                model.strips.push_back(strip);
            }
            if (horizontal)
                for (const auto& voxel : rotated[part])
                    if (voxelInfo(voxel.voxel).lifting) extendSpan(restPoint(part, voxel.center).x);
        }
        AircraftAnalysis::summarizeLift(model, std::max(model.span, right - left + cellSize));
    }
    const auto massSummary = AircraftAnalysis::massProperties(voxels, cellSize);
    model.mass = massSummary.mass;
    model.centerOfMass = massSummary.center;
    model.inertia = massSummary.mass > 0 ? massSummary.inertia : glm::mat3{1};
    AircraftAnalysis::bodyDrag(voxels, cellSize, model);
    // The flight assist predicts lift from the whole airframe's lift curve, tail and downwash included.
    if (model.referenceArea > 0)
    {
        constexpr float speed = 40.0f, step = 0.07f;
        const float pressureArea = 0.5f * 1.225f * speed * speed * model.referenceArea;
        const auto lift = [&](float alpha) {
            const glm::vec3 velocity{0, -std::sin(alpha) * speed, -std::cos(alpha) * speed};
            const auto loads = aerodynamicLoads(model, model.centerOfMass, velocity, glm::vec3{0}, 1.225f, {});
            return glm::dot(loads.force, glm::vec3{0, std::cos(alpha), -std::sin(alpha)}) / pressureArea;
        };
        const float zero = lift(0.0f);
        const float slope = (lift(step) - zero) / step;
        if (slope > 0.1f)
        {
            model.zeroLift = zero;
            model.liftSlope = slope;
        }
    }
    model.intactReferenceArea = intactReferenceArea_ > 0 ? intactReferenceArea_ : model.referenceArea;
    model.controls = channels_;
    // Every attached propeller takes an equal share of the surviving engine power.
    std::size_t attached = 0;
    for (std::size_t i = 0; i < propellers_.size(); ++i) attached += propellerAttached(i);
    const float rating = attached ? enginePower() / (stockEnginePower * static_cast<float>(attached)) : 0.0f;
    for (std::size_t i = 0; i < propellers_.size(); ++i)
        model.engines.push_back({propellers_[i].mount, propellerReports_[i].direction, rating, propellerAttached(i) ? 1.0f : 0.0f});
    return model;
}

void AircraftStructure::updateAircraft(Aircraft& aircraft) const
{
    aircraft.aero = aeroModel();
    aircraft.aero.mass = mass();
    aircraft.currentMass = aircraft.loadedMass();
    auto& integrity = aircraft.integrity;
    integrity.airframe = originalAirframe_ ? static_cast<float>(parts_[0].count()) / originalAirframe_ : 0.0f;
    const auto wingArea = wingAreas(aircraft.aero, camberedWings_);
    for (std::size_t side = 0; side < 2; ++side)
        integrity.wings[side] = intactWingArea_[side] > 0 ? std::min(1.0f, wingArea[side] / intactWingArea_[side]) : 0.0f;
    integrity.engine = 0;
    std::size_t engines = 0;
    for (std::size_t i = 0; i < modules_.size(); ++i)
        if (layout_.modules[i].kind() == ModuleKind::engine)
        {
            integrity.engine += moduleHealth(i);
            ++engines;
        }
    if (engines) integrity.engine /= static_cast<float>(engines);
    aircraft.thrustMount = propellers_.empty() ? std::nullopt : std::optional{propellers_.front().mount};

    aircraft.wheelCount = static_cast<unsigned int>(std::min(wheels_.size(), LandingGear::maxWheels));
    aircraft.installedGear = static_cast<std::uint8_t>((1u << aircraft.wheelCount) - 1);
    aircraft.steerableGear = aircraft.standardGear = 0;
    for (std::size_t i = 0; i < aircraft.wheelCount; ++i)
    {
        const auto& mount = layout_.wheels[i];
        aircraft.gearHubs[i] = wheels_[i].hub;
        aircraft.gearRotations[i] = mount.rotation;
        if (mount.steerable) aircraft.steerableGear |= 1u << i;
        if (mount.brakes) aircraft.standardGear |= 1u << i;
        if (!parts_[0].get(wheels_[i].cell)) aircraft.failedGear |= static_cast<std::uint8_t>(1u << i);
    }
    // A missing engine still allows a glide. Loss of the central airframe ends pilot control.
    aircraft.crashed = fatalDamage();
    if (aircraft.crashed) aircraft.throttle = aircraft.enginePower = 0;
}
