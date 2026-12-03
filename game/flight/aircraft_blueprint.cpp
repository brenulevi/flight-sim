#include "aircraft_blueprint.h"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <stdexcept>
#include <string>
#include <glm/common.hpp>
#include <glm/geometric.hpp>

#include "airplane_mesh.h"
#include "aircraft_weapon.h"
#include "landing_gear.h"

namespace
{
    constexpr auto currentHeader = "MINEFLIGHT-AIRCRAFT 9";
    constexpr auto shapedModuleHeader = "MINEFLIGHT-AIRCRAFT 8";
    constexpr auto solidModuleHeader = "MINEFLIGHT-AIRCRAFT 7";
    constexpr auto rotationHeader = "MINEFLIGHT-AIRCRAFT 6";
    constexpr auto loadoutHeader = "MINEFLIGHT-AIRCRAFT 5";
    constexpr auto componentHeader = "MINEFLIGHT-AIRCRAFT 4";

    bool unitDirection(glm::vec3 direction)
    {
        return std::isfinite(direction.x) && std::isfinite(direction.y) && std::isfinite(direction.z) &&
               std::abs(glm::length(direction) - 1.0f) < 1e-3f;
    }

    bool unitRotation(glm::quat rotation)
    {
        return std::abs(glm::dot(rotation, rotation) - 1.0f) < 1e-3f;
    }

    // Stock part 0 contains the tail surfaces as well as the cabin.
    BlockType stockAirframeBlock(glm::vec3 p, std::uint8_t color)
    {
        if (p.z >= 2.6f && (std::abs(p.x) >= 0.3f || p.y >= 0.5f)) return BlockType::stabilizer;
        if (color == 4 && p.y > 0.4f) return BlockType::canopy;
        return BlockType::frame;
    }

    std::string cleanName(std::string_view name)
    {
        std::string result;
        for (const char c : name)
        {
            if (result.size() == 14) break;
            const auto upper = static_cast<char>(std::toupper(static_cast<unsigned char>(c)));
            if ((upper >= 'A' && upper <= 'Z') || (upper >= '0' && upper <= '9') || upper == ' ' || upper == '-')
                result.push_back(upper);
        }
        while (!result.empty() && result.back() == ' ') result.pop_back();
        result.erase(0, result.find_first_not_of(' ') == std::string::npos ? result.size() : result.find_first_not_of(' '));
        return result;
    }
}

AircraftBlueprint::AircraftBlueprint(Empty)
    : voxels_(origin, size, cellSize), groups_(origin, size, cellSize)
{
}

AircraftBlueprint::AircraftBlueprint() : AircraftBlueprint(stock()) {}

const AircraftBlueprint& AircraftBlueprint::stock()
{
    static const AircraftBlueprint design = [] {
        auto result = fromParts(AirplaneMesh::voxelParts());
        // Mesh voxelization leaves a few unpaired cells; the stock airplane is exactly symmetric.
        std::vector<std::tuple<glm::ivec3, std::uint8_t, std::uint8_t>> missing;
        result.forEachVoxel([&](glm::ivec3 cell, std::uint8_t voxel, std::uint8_t group) {
            const auto p = result.center(cell);
            const auto mirror = result.cellAt({-p.x, p.y, p.z});
            if (!result.voxel(mirror)) missing.emplace_back(mirror, voxel, group);
        });
        for (const auto& [cell, voxel, group] : missing)
        {
            // Mirrored roll surfaces belong to the opposite aileron.
            auto mirrored = group;
            if (group == 1 || group == 2) mirrored = static_cast<std::uint8_t>(3 - group);
            result.voxels_.set(cell, voxel);
            result.groups_.set(cell, mirrored);
            result.include(cell);
        }
        // The engine in the nose bay, the fuel tank ahead of the cockpit and the ammunition behind it.
        const auto model = [](std::string_view name) {
            return static_cast<std::uint8_t>(std::ranges::find(moduleModels, name, &ModuleModel::name) - moduleModels.begin());
        };
        for (const auto& [name, corner] : {std::pair{"RADIAL 9", glm::ivec3{75, 25, 44}}, std::pair{"TANK M", glm::ivec3{78, 26, 62}},
                                           std::pair{"PILOT", glm::ivec3{78, 30, 75}}, std::pair{"AMMO L", glm::ivec3{77, 26, 84}}})
        {
            const ModuleMount module{model(name), corner};
            const auto size = module.size();
            for (int z = 0; z < size.z; ++z)
                for (int y = 0; y < size.y; ++y)
                    for (int x = 0; x < size.x; ++x)
                    {
                        result.voxels_.set(corner + glm::ivec3{x, y, z}, 0);
                        result.groups_.set(corner + glm::ivec3{x, y, z}, 0);
                    }
            if (!result.addModule(module)) throw std::logic_error("Stock module does not fit");
        }
        constexpr std::array bombs{BombType::light, BombType::medium, BombType::heavy};
        for (std::size_t pair = 0; pair < bombs.size(); ++pair)
        {
            const int leftX = 54 + 7 * static_cast<int>(pair);
            for (const int x : {leftX, size.x - 1 - leftX})
                for (int y = 1; y < size.y; ++y)
                    if (result.addPylon({{x, y, 74}, bombs[pair]})) break;
        }
        result.stock_ = true;
        return result;
    }();
    return design;
}

AircraftBlueprint AircraftBlueprint::blank()
{
    return AircraftBlueprint(Empty{});
}

AircraftBlueprint AircraftBlueprint::fromParts(const std::array<VoxelGrid, 7>& parts)
{
    AircraftBlueprint result{Empty{}};
    // Wings and the tail surfaces are lifting blocks; movable parts become control groups.
    constexpr std::array<BlockType, 7> types{BlockType::frame, BlockType::wing, BlockType::wing, BlockType::wing,
                                             BlockType::wing, BlockType::stabilizer, BlockType::stabilizer};
    constexpr std::array<std::uint8_t, 7> groups{0, 0, 0, 1, 2, 3, 4};
    for (std::size_t index = 0; index < parts.size(); ++index)
    {
        const auto& grid = parts[index];
        const auto extent = grid.size();
        for (int z = 0; z < extent.z; ++z)
            for (int y = 0; y < extent.y; ++y)
                for (int x = 0; x < extent.x; ++x)
                {
                    const auto material = grid.get({x, y, z});
                    if (!material) continue;
                    const auto point = grid.center({x, y, z});
                    const auto cell = result.cellAt(point);
                    if (!result.inBounds(cell)) continue;
                    const auto color = static_cast<std::uint8_t>(std::clamp<int>(material, 1, paintColorCount));
                    const auto type = index == 0 ? stockAirframeBlock(point, color) : types[index];
                    // A few interface voxels overlap; the movable surface keeps them.
                    if (groups[index] == 0 && result.voxel(cell)) continue;
                    result.voxels_.set(cell, encodeVoxel(type, color));
                    result.groups_.set(cell, groups[index]);
                    result.include(cell);
                }
    }

    const auto& origins = AirplaneMesh::partOrigins;
    const auto control = [&](std::string name, ControlAxis axis, float degrees, glm::vec3 pivot, glm::vec3 hingeAxis) {
        ControlGroup group;
        group.name = std::move(name);
        group.axes[static_cast<std::size_t>(axis)] = true;
        group.maxDeflection = glm::radians(degrees);
        group.hinge = std::array{pivot - hingeAxis * 0.5f, pivot + hingeAxis * 0.5f};
        result.layout_.controls.push_back(group);
    };
    control("L AILERON", ControlAxis::roll, 27, origins[3], {1, 0, 0});
    control("R AILERON", ControlAxis::roll, 27, origins[4], {1, 0, 0});
    control("ELEVATOR", ControlAxis::pitch, 29, origins[5], {1, 0, 0});
    control("RUDDER", ControlAxis::yaw, 26, origins[6], {0, 1, 0});

    const auto nearestFrame = [&](glm::vec3 point, auto&& better) {
        std::optional<glm::ivec3> best;
        result.forEachVoxel([&](glm::ivec3 cell, std::uint8_t, std::uint8_t group) {
            if (group == 0 && (!best || better(result.center(cell), result.center(*best), point))) best = cell;
        });
        return best;
    };
    const auto closer = [](glm::vec3 a, glm::vec3 b, glm::vec3 target) {
        return glm::distance(a, target) < glm::distance(b, target);
    };
    if (const auto nose = nearestFrame(glm::vec3{0.05f, 0.05f, -4.5f}, closer))
        result.layout_.propellers.push_back({*nose, {0, 0, -1}, {0, 0, -1}});
    for (std::size_t i = 0; i < LandingGear::hubs.size(); ++i)
    {
        const auto hub = LandingGear::hubs[i];
        auto cell = result.cellAt(hub + glm::vec3{i == 0 ? 0.05f : 0.0f, 0, 0});
        for (; cell.y < size.y; ++cell.y)
            if (result.mountable(cell))
            {
                result.layout_.wheels.push_back({cell, result.center(cell).y - hub.y, i == 0, true});
                break;
            }
    }
    result.stock_ = true;
    return result;
}

bool AircraftBlueprint::inBounds(glm::ivec3 cell) const
{
    return glm::all(glm::greaterThanEqual(cell, glm::ivec3{0})) && glm::all(glm::lessThan(cell, size));
}

glm::ivec3 AircraftBlueprint::cellAt(glm::vec3 point) const
{
    return glm::ivec3(glm::floor((point - origin) / cellSize));
}

void AircraftBlueprint::include(glm::ivec3 cell)
{
    low_ = glm::min(low_, cell);
    high_ = glm::max(high_, cell);
}

void AircraftBlueprint::forEachVoxel(const std::function<void(glm::ivec3, std::uint8_t, std::uint8_t)>& visit) const
{
    for (int z = low_.z; z <= high_.z; ++z)
        for (int y = low_.y; y <= high_.y; ++y)
            for (int x = low_.x; x <= high_.x; ++x)
            {
                const glm::ivec3 cell{x, y, z};
                if (const auto value = voxels_.get(cell)) visit(cell, value, groups_.get(cell));
            }
}

std::size_t AircraftBlueprint::count() const
{
    std::size_t total = 0;
    forEachVoxel([&](glm::ivec3, std::uint8_t, std::uint8_t) { ++total; });
    return total;
}

AircraftLoadoutCapacity AircraftBlueprint::loadoutCapacity() const
{
    AircraftLoadoutCapacity capacity;
    float rounds = 0;
    for (const auto& module : layout_.modules)
    {
        if (module.kind() == ModuleKind::fuel) capacity.fuelLiters += static_cast<int>(module.info().value);
        if (module.kind() == ModuleKind::ammo) rounds += module.info().value;
    }
    // Box sizes are given in standard rounds; lighter rounds pack denser.
    for (std::size_t i = 0; i < capacity.ammoRounds.size(); ++i)
        capacity.ammoRounds[i] = static_cast<int>(rounds * static_cast<float>(aircraftAmmoPresets[i].capacityPercent) / 100.0f);
    return capacity;
}

void AircraftBlueprint::setLoadout(const AircraftLoadout& loadout)
{
    if (loadout.ammo >= AircraftAmmo::count || loadout.rounds.value_or(0) < 0 || loadout.fuelLiters.value_or(0) < 0)
        throw std::invalid_argument("Invalid aircraft loadout");
    layout_.loadout = loadout;
}

std::optional<std::pair<glm::ivec3, glm::ivec3>> AircraftBlueprint::bounds() const
{
    std::optional<std::pair<glm::ivec3, glm::ivec3>> result;
    forEachVoxel([&](glm::ivec3 cell, std::uint8_t, std::uint8_t) {
        if (!result) result.emplace(cell, cell);
        result->first = glm::min(result->first, cell);
        result->second = glm::max(result->second, cell);
    });
    return result;
}

std::optional<VoxelHit> AircraftBlueprint::trace(glm::vec3 start, glm::vec3 end) const
{
    return voxels_.trace(start, end);
}

void AircraftBlueprint::dropMounts(glm::ivec3 cell)
{
    std::erase_if(layout_.propellers, [&](const PropellerMount& propeller) { return propeller.cell == cell; });
    std::erase_if(layout_.wheels, [&](const WheelMount& wheel) { return wheel.cell == cell; });
    std::erase_if(layout_.pylons, [&](const PylonMount& pylon) { return pylon.cell == cell; });
}

void AircraftBlueprint::fillModule(const ModuleMount& module, bool place)
{
    module.forEachVoxel([&](glm::ivec3 cell, std::uint8_t value) {
        voxels_.set(cell, place ? value : 0);
        groups_.set(cell, 0);
        if (place)
        {
            include(cell);
            std::erase_if(layout_.pylons, [&](const PylonMount& pylon) { return pylon.cell == cell + glm::ivec3{0, 1, 0}; });
        }
        else dropMounts(cell);
    });
}

bool AircraftBlueprint::canPlace(const ModuleMount& module) const
{
    if (module.model >= moduleModels.size() || module.orientation > 2 || layout_.modules.size() >= AircraftLayout::maxModules)
        return false;
    if (module.kind() == ModuleKind::pilot && (layout_.pilot() || module.orientation != 0)) return false;
    if (module.kind() == ModuleKind::fuel && layout_.moduleCount(ModuleKind::fuel) >= AircraftLayout::maxTanks) return false;
    if (module.kind() == ModuleKind::ammo && layout_.moduleCount(ModuleKind::ammo) >= AircraftLayout::maxAmmoBoxes) return false;
    const auto size = module.size();
    if (!inBounds(module.cell) || !inBounds(module.cell + size - 1)) return false;
    bool clear = true;
    module.forEachVoxel([&](glm::ivec3 cell, std::uint8_t) { clear &= !voxels_.get(cell); });
    return clear;
}

bool AircraftBlueprint::addModule(const ModuleMount& module)
{
    if (!canPlace(module)) return false;
    fillModule(module, true);
    layout_.modules.push_back(module);
    stock_ = false;
    return true;
}

bool AircraftBlueprint::removeModule(std::size_t index)
{
    if (index >= layout_.modules.size()) return false;
    fillModule(layout_.modules[index], false);
    layout_.modules.erase(layout_.modules.begin() + static_cast<std::ptrdiff_t>(index));
    stock_ = false;
    return true;
}

std::optional<std::size_t> AircraftBlueprint::moduleAt(glm::ivec3 cell) const
{
    if (!moduleVoxel(voxel(cell))) return std::nullopt;
    for (std::size_t i = 0; i < layout_.modules.size(); ++i)
        if (layout_.modules[i].contains(cell)) return i;
    return std::nullopt;
}

std::optional<glm::ivec3> AircraftBlueprint::seat() const
{
    const auto pilot = layout_.pilot();
    if (!pilot) return std::nullopt;
    const auto& module = layout_.modules[*pilot];
    return module.cell + module.size() / 2;
}

bool AircraftBlueprint::setVoxel(glm::ivec3 cell, std::uint8_t value, std::uint8_t group)
{
    if (!inBounds(cell) || !validVoxel(value) || group > layout_.controls.size()) return false;
    if (moduleVoxel(value) || moduleVoxel(voxels_.get(cell))) return false;
    if (!value) group = 0;
    if (voxels_.get(cell) == value && groups_.get(cell) == group) return false;
    if (!value || group) dropMounts(cell);
    if (value && !voxel(cell))
        std::erase_if(layout_.pylons, [&](const PylonMount& pylon) { return pylon.cell == cell + glm::ivec3{0, 1, 0}; });
    voxels_.set(cell, value);
    groups_.set(cell, group);
    if (value) include(cell);
    stock_ = false;
    return true;
}

bool AircraftBlueprint::setGroup(glm::ivec3 cell, std::uint8_t group)
{
    if (!voxel(cell) || moduleVoxel(voxel(cell)) || group > layout_.controls.size() || groups_.get(cell) == group) return false;
    if (group) dropMounts(cell);
    groups_.set(cell, group);
    stock_ = false;
    return true;
}

VoxelGrid AircraftBlueprint::part(std::size_t index) const
{
    glm::ivec3 low{size}, high{-1};
    forEachVoxel([&](glm::ivec3 cell, std::uint8_t, std::uint8_t group) {
        if (group != index) return;
        low = glm::min(low, cell);
        high = glm::max(high, cell);
    });
    if (high.x < low.x) return VoxelGrid(origin, {1, 1, 1}, cellSize);
    VoxelGrid grid(center(low) - glm::vec3{cellSize * 0.5f}, high - low + 1, cellSize);
    for (int z = low.z; z <= high.z; ++z)
        for (int y = low.y; y <= high.y; ++y)
            for (int x = low.x; x <= high.x; ++x)
            {
                const glm::ivec3 cell{x, y, z};
                if (groups_.get(cell) == index)
                    if (const auto value = voxels_.get(cell)) grid.set(cell - low, value);
            }
    return grid;
}

bool AircraftBlueprint::mountable(glm::ivec3 cell) const
{
    return voxel(cell) != 0 && group(cell) == 0;
}

std::optional<std::size_t> AircraftBlueprint::addControl(std::string name)
{
    if (layout_.controls.size() >= AircraftLayout::maxControls) return std::nullopt;
    ControlGroup group;
    group.name = cleanName(name);
    if (group.name.empty()) group.name = "CONTROL " + std::to_string(layout_.controls.size() + 1);
    layout_.controls.push_back(group);
    stock_ = false;
    return layout_.controls.size() - 1;
}

bool AircraftBlueprint::removeControl(std::size_t index)
{
    if (index >= layout_.controls.size()) return false;
    const auto removed = static_cast<std::uint8_t>(index + 1);
    forEachVoxel([&](glm::ivec3 cell, std::uint8_t, std::uint8_t group) {
        if (group == removed) groups_.set(cell, 0);
        else if (group > removed) groups_.set(cell, static_cast<std::uint8_t>(group - 1));
    });
    layout_.controls.erase(layout_.controls.begin() + static_cast<std::ptrdiff_t>(index));
    stock_ = false;
    return true;
}

ControlGroup& AircraftBlueprint::control(std::size_t index)
{
    stock_ = false;
    return layout_.controls.at(index);
}

bool AircraftBlueprint::addPropeller(const PropellerMount& propeller)
{
    if (layout_.propellers.size() >= AircraftLayout::maxPropellers || !mountable(propeller.cell) ||
        !unitDirection(propeller.direction) || !unitDirection(propeller.normal) || !unitRotation(propeller.rotation)) return false;
    layout_.propellers.push_back(propeller);
    stock_ = false;
    return true;
}

bool AircraftBlueprint::removePropeller(std::size_t index)
{
    if (index >= layout_.propellers.size()) return false;
    layout_.propellers.erase(layout_.propellers.begin() + static_cast<std::ptrdiff_t>(index));
    stock_ = false;
    return true;
}

PropellerMount& AircraftBlueprint::propeller(std::size_t index)
{
    stock_ = false;
    return layout_.propellers.at(index);
}

bool AircraftBlueprint::addWheel(const WheelMount& wheel)
{
    if (layout_.wheels.size() >= AircraftLayout::maxWheels || !mountable(wheel.cell) ||
        !(wheel.strut >= 0.2f && wheel.strut <= 2.5f) || !unitRotation(wheel.rotation)) return false;
    layout_.wheels.push_back(wheel);
    stock_ = false;
    return true;
}

bool AircraftBlueprint::removeWheel(std::size_t index)
{
    if (index >= layout_.wheels.size()) return false;
    layout_.wheels.erase(layout_.wheels.begin() + static_cast<std::ptrdiff_t>(index));
    stock_ = false;
    return true;
}

WheelMount& AircraftBlueprint::wheel(std::size_t index)
{
    stock_ = false;
    return layout_.wheels.at(index);
}

std::optional<glm::vec3> AircraftBlueprint::wheelHub(std::size_t index) const
{
    const auto& mount = layout_.wheels.at(index);
    if (!mountable(mount.cell)) return std::nullopt;
    return mountPosition(mount.cell) + mount.rotation * glm::vec3{0, -mount.strut, 0};
}

glm::vec3 AircraftBlueprint::mountPosition(glm::ivec3 cell) const
{
    auto point = center(cell);
    if (std::abs(point.x) < cellSize && voxel(cellAt({-point.x, point.y, point.z}))) point.x = 0;
    return point;
}

bool AircraftBlueprint::canAddPylon(glm::ivec3 cell) const
{
    return layout_.pylons.size() < AircraftLayout::maxPylons && mountable(cell) &&
           !voxel(cell - glm::ivec3{0, 1, 0}) &&
           std::ranges::none_of(layout_.pylons, [&](const PylonMount& installed) { return installed.cell == cell; });
}

bool AircraftBlueprint::addPylon(const PylonMount& pylon)
{
    if (pylon.bomb >= BombType::count || !canAddPylon(pylon.cell)) return false;
    layout_.pylons.push_back(pylon);
    stock_ = false;
    return true;
}

bool AircraftBlueprint::removePylon(std::size_t index)
{
    if (index >= layout_.pylons.size()) return false;
    layout_.pylons.erase(layout_.pylons.begin() + static_cast<std::ptrdiff_t>(index));
    stock_ = false;
    return true;
}

bool AircraftBlueprint::setPylonBomb(std::size_t index, BombType bomb)
{
    if (index >= layout_.pylons.size() || bomb >= BombType::count || layout_.pylons[index].bomb == bomb) return false;
    layout_.pylons[index].bomb = bomb;
    stock_ = false;
    return true;
}

AircraftBlueprint::Snapshot AircraftBlueprint::snapshot() const
{
    Snapshot result;
    forEachVoxel([&](glm::ivec3 cell, std::uint8_t value, std::uint8_t group) {
        result.cells.push_back(static_cast<std::uint32_t>((cell.z * size.y + cell.y) * size.x + cell.x));
        result.values.push_back(static_cast<std::uint16_t>(value | (group << 8)));
    });
    result.layout = layout_;
    result.stock = stock_;
    return result;
}

void AircraftBlueprint::restore(const Snapshot& snapshot)
{
    voxels_.clear();
    groups_.clear();
    low_ = size;
    high_ = glm::ivec3{-1};
    for (std::size_t i = 0; i < snapshot.cells.size(); ++i)
    {
        const auto index = static_cast<int>(snapshot.cells[i]);
        const glm::ivec3 cell{index % size.x, (index / size.x) % size.y, index / (size.x * size.y)};
        voxels_.set(cell, static_cast<std::uint8_t>(snapshot.values[i] & 0xff));
        groups_.set(cell, static_cast<std::uint8_t>(snapshot.values[i] >> 8));
        include(cell);
    }
    layout_ = snapshot.layout;
    stock_ = snapshot.stock;
}

void AircraftBlueprint::save(const std::filesystem::path& path) const
{
    auto temporary = path;
    temporary += ".tmp";
    try
    {
        std::ofstream file(temporary, std::ios::binary);
        file.exceptions(std::ios::badbit | std::ios::failbit);
        file << std::setprecision(9) << currentHeader << '\n';
        const auto writeCell = [&](glm::ivec3 cell) { file << cell.x << ' ' << cell.y << ' ' << cell.z; };
        const auto writeVector = [&](glm::vec3 v) { file << v.x << ' ' << v.y << ' ' << v.z; };
        const auto writeRotation = [&](glm::quat q) { file << ' ' << q.w << ' ' << q.x << ' ' << q.y << ' ' << q.z; };
        file << "controls " << layout_.controls.size() << '\n';
        for (const auto& control : layout_.controls)
        {
            file << "control " << control.axes[0] << control.axes[1] << control.axes[2] << ' ' << control.inverted << ' '
                 << control.maxDeflection << ' ' << control.hinge.has_value();
            if (control.hinge)
            {
                file << ' ';
                writeVector((*control.hinge)[0]);
                file << ' ';
                writeVector((*control.hinge)[1]);
            }
            writeRotation(control.rotation);
            file << ' ' << control.name << '\n';
        }
        file << "propellers " << layout_.propellers.size() << '\n';
        for (const auto& propeller : layout_.propellers)
        {
            file << "propeller ";
            writeCell(propeller.cell);
            file << ' ';
            writeVector(propeller.normal);
            file << ' ';
            writeVector(propeller.direction);
            writeRotation(propeller.rotation);
            file << '\n';
        }
        file << "wheels " << layout_.wheels.size() << '\n';
        for (const auto& wheel : layout_.wheels)
        {
            file << "wheel ";
            writeCell(wheel.cell);
            file << ' ' << wheel.strut << ' ' << wheel.steerable << ' ' << wheel.brakes;
            writeRotation(wheel.rotation);
            file << '\n';
        }
        const auto& loadout = layout_.loadout;
        file << "loadout " << static_cast<int>(loadout.ammo) << ' ' << loadout.rounds.value_or(-1) << ' '
             << loadout.fuelLiters.value_or(-1) << '\n';
        file << "pylons " << layout_.pylons.size() << '\n';
        for (const auto& pylon : layout_.pylons)
        {
            file << "pylon ";
            writeCell(pylon.cell);
            file << ' ' << static_cast<int>(pylon.bomb) << '\n';
        }
        file << "modules " << layout_.modules.size() << '\n';
        for (const auto& module : layout_.modules)
        {
            file << "module " << module.info().name << '|' << ' ';
            writeCell(module.cell);
            file << ' ' << static_cast<int>(module.orientation) << ' ' << module.solidEngine << '\n';
        }
        std::size_t voxels = 0;
        forEachVoxel([&](glm::ivec3, std::uint8_t value, std::uint8_t) { voxels += !moduleVoxel(value); });
        file << "voxels " << voxels << '\n';
        forEachVoxel([&](glm::ivec3 cell, std::uint8_t value, std::uint8_t group) {
            if (moduleVoxel(value)) return;
            writeCell(cell);
            file << ' ' << static_cast<int>(value) << ' ' << static_cast<int>(group) << '\n';
        });
        file.close();
        std::filesystem::rename(temporary, path);
    }
    catch (...)
    {
        std::error_code ignored;
        std::filesystem::remove(temporary, ignored);
        throw;
    }
}

AircraftBlueprint AircraftBlueprint::load(const std::filesystem::path& path)
{
    std::ifstream file(path, std::ios::binary);
    if (!file) throw std::runtime_error("Aircraft blueprint is missing");
    std::string header;
    char character;
    while (header.size() < 32 && file.get(character) && character != '\n') header.push_back(character);
    if (!header.empty() && header.back() == '\r') header.pop_back();
    const bool current = header == currentHeader;
    const bool hasShapedModules = current || header == shapedModuleHeader;
    const bool hasModules = hasShapedModules || header == solidModuleHeader;
    if (!hasModules && header != rotationHeader && header != loadoutHeader && header != componentHeader) return loadLegacy(file, header);

    AircraftBlueprint result{Empty{}};
    const auto fail = [](const char* message) { throw std::runtime_error(message); };
    const auto expect = [&](std::string_view word) {
        std::string token;
        if (!(file >> token) || token != word) fail("Invalid aircraft blueprint section");
    };
    const auto readCell = [&] {
        glm::ivec3 cell;
        if (!(file >> cell.x >> cell.y >> cell.z) || !result.inBounds(cell)) fail("Aircraft cell outside the build volume");
        return cell;
    };
    const auto readVector = [&] {
        glm::vec3 v;
        if (!(file >> v.x >> v.y >> v.z) || !std::isfinite(v.x) || !std::isfinite(v.y) || !std::isfinite(v.z))
            fail("Invalid aircraft vector");
        return v;
    };
    const auto readRotation = [&] {
        glm::quat rotation = neutralPartRotation;
        if ((hasModules || header == rotationHeader) && (!(file >> rotation.w >> rotation.x >> rotation.y >> rotation.z) || !unitRotation(rotation)))
            fail("Invalid component rotation");
        return rotation;
    };
    const auto readCount = [&](std::string_view word, std::size_t limit) {
        expect(word);
        std::size_t count;
        if (!(file >> count) || count > limit) fail("Too many aircraft components");
        return count;
    };
    auto& layout = result.layout_;
    if (!hasModules)
    {
        // Earlier seats sat on a frame voxel; designs now need a pilot module.
        expect("seat");
        bool hasSeat;
        if (!(file >> hasSeat)) fail("Invalid seat");
        if (hasSeat) readCell();
    }
    for (auto n = readCount("controls", AircraftLayout::maxControls); n > 0; --n)
    {
        expect("control");
        ControlGroup control;
        std::string axes;
        bool hinged;
        if (!(file >> axes >> control.inverted >> control.maxDeflection >> hinged) || axes.size() != 3 ||
            !(control.maxDeflection > 0 && control.maxDeflection < 1.6f)) fail("Invalid control group");
        for (std::size_t i = 0; i < 3; ++i) control.axes[i] = axes[i] == '1';
        if (hinged) control.hinge = std::array{readVector(), readVector()};
        control.rotation = readRotation();
        std::string name;
        std::getline(file, name);
        control.name = cleanName(name);
        layout.controls.push_back(control);
    }
    // Earlier engine mounts become propellers; their propeller or jet kind is dropped.
    for (auto n = readCount(hasModules ? "propellers" : "engines", AircraftLayout::maxPropellers); n > 0; --n)
    {
        expect(hasModules ? "propeller" : "engine");
        PropellerMount propeller;
        propeller.cell = readCell();
        propeller.normal = readVector();
        propeller.direction = readVector();
        int kind = 0;
        if ((!hasModules && !(file >> kind)) || kind < 0 || kind > 1 ||
            !unitDirection(propeller.normal) || !unitDirection(propeller.direction)) fail("Invalid propeller");
        propeller.rotation = readRotation();
        layout.propellers.push_back(propeller);
    }
    for (auto n = readCount("wheels", AircraftLayout::maxWheels); n > 0; --n)
    {
        expect("wheel");
        WheelMount wheel;
        wheel.cell = readCell();
        if (!(file >> wheel.strut >> wheel.steerable >> wheel.brakes) || !(wheel.strut >= 0.2f && wheel.strut <= 2.5f))
            fail("Invalid wheel");
        wheel.rotation = readRotation();
        layout.wheels.push_back(wheel);
    }
    if (header != componentHeader)
    {
        expect("loadout");
        int ammo, rounds, fuel;
        if (!(file >> ammo >> rounds >> fuel) || ammo < 0 || ammo >= static_cast<int>(AircraftAmmo::count) ||
            rounds < -1 || fuel < -1) fail("Invalid aircraft loadout");
        layout.loadout.ammo = static_cast<AircraftAmmo>(ammo);
        if (rounds >= 0) layout.loadout.rounds = rounds;
        if (fuel >= 0) layout.loadout.fuelLiters = fuel;
    }
    std::vector<PylonMount> pylons;
    if (current)
        for (auto n = readCount("pylons", AircraftLayout::maxPylons); n > 0; --n)
        {
            expect("pylon");
            const auto cell = readCell();
            int bomb;
            if (!(file >> bomb) || bomb < 0 || bomb >= static_cast<int>(BombType::count)) fail("Invalid pylon loadout");
            pylons.push_back({cell, static_cast<BombType>(bomb)});
        }
    std::vector<ModuleMount> modules;
    if (hasModules)
        for (auto n = readCount("modules", AircraftLayout::maxModules); n > 0; --n)
        {
            expect("module");
            std::string name;
            file >> std::ws;
            if (!std::getline(file, name, '|')) fail("Invalid module");
            const auto model = std::ranges::find(moduleModels, name, &ModuleModel::name);
            if (model == moduleModels.end()) fail("Unknown module");
            ModuleMount module;
            module.model = static_cast<std::uint8_t>(model - moduleModels.begin());
            module.cell = readCell();
            int orientation;
            if (!(file >> orientation) || orientation < 0 || orientation > 2) fail("Invalid module orientation");
            module.orientation = static_cast<std::uint8_t>(orientation);
            if (hasShapedModules)
            {
                if (!(file >> module.solidEngine) || (module.solidEngine && !model->engineShape)) fail("Invalid module shape");
            }
            else module.solidEngine = model->engineShape.has_value();
            modules.push_back(module);
        }
    for (auto n = readCount("voxels", static_cast<std::size_t>(size.x) * size.y * size.z); n > 0; --n)
    {
        const auto cell = readCell();
        int value, group;
        if (!(file >> value >> group) || value <= 0 || value > 255 || !validVoxel(static_cast<std::uint8_t>(value)) ||
            group < 0 || group > static_cast<int>(layout.controls.size())) fail("Invalid aircraft voxel");
        auto voxel = static_cast<std::uint8_t>(value);
        if (moduleVoxel(voxel))
        {
            // Earlier engine blocks were painted freely; modules are stored separately.
            if (hasModules) fail("Module voxel outside a module");
            if (voxelColor(voxel) == 0 || voxelColor(voxel) > paintColorCount) fail("Invalid aircraft voxel");
            voxel = encodeVoxel(BlockType::frame, voxelColor(voxel));
        }
        result.voxels_.set(cell, voxel);
        result.groups_.set(cell, static_cast<std::uint8_t>(group));
        result.include(cell);
    }
    file >> std::ws;
    if (file.peek() != std::char_traits<char>::eof()) fail("Unexpected aircraft blueprint data");
    for (const auto& module : modules)
        if (!result.addModule(module)) fail("Module overlaps the airframe");
    for (const auto& propeller : layout.propellers)
        if (!result.mountable(propeller.cell)) fail("Propeller is not mounted on the airframe");
    for (const auto& wheel : layout.wheels)
        if (!result.mountable(wheel.cell)) fail("Wheel is not mounted on the airframe");
    for (const auto& pylon : pylons)
        if (!result.addPylon(pylon)) fail("Invalid pylon mount");
    return result;
}

// Formats 1-3 stored the seven stock parts in padded grids around the stock volumes.
AircraftBlueprint AircraftBlueprint::loadLegacy(std::istream& file, const std::string& header)
{
    const bool wingsOnly = header == "MINEFLIGHT-WINGS 1";
    const bool version3 = header == "MINEFLIGHT-AIRCRAFT 3";
    if (!wingsOnly && !version3 && header != "MINEFLIGHT-AIRCRAFT 2")
        throw std::runtime_error("Invalid aircraft blueprint header");

    const auto& stockParts = AirplaneMesh::voxelParts();
    std::array<VoxelGrid, 7> parts;
    for (std::size_t index = 0; index < parts.size(); ++index)
    {
        const glm::ivec3 padding = index == 1 || index == 2 ? glm::ivec3{10, 2, 10} : glm::ivec3{10, 8, 10};
        const auto& stockPart = stockParts[index];
        const auto extent = stockPart.size();
        auto& grid = parts[index];
        grid = VoxelGrid(stockPart.origin() - glm::vec3(padding) * stockPart.cellSize(), extent + padding * 2,
                         stockPart.cellSize());
        for (int z = 0; z < extent.z; ++z)
            for (int y = 0; y < extent.y; ++y)
                for (int x = 0; x < extent.x; ++x)
                    grid.set(glm::ivec3{x, y, z} + padding, stockPart.get({x, y, z}));
    }
    const auto readGrid = [&](VoxelGrid& grid) {
        const auto extent = grid.size();
        char voxel;
        for (int z = 0; z < extent.z; ++z)
            for (int y = 0; y < extent.y; ++y)
            {
                for (int x = 0; x < extent.x; ++x)
                {
                    if (!file.get(voxel) || voxel < '0' || voxel > '4') throw std::runtime_error("Invalid aircraft voxel");
                    grid.set({x, y, z}, static_cast<std::uint8_t>(voxel - '0'));
                }
                if (!file.get(voxel)) throw std::runtime_error("Invalid aircraft voxel row");
                if (voxel == '\r' && !file.get(voxel)) throw std::runtime_error("Invalid aircraft voxel row");
                if (voxel != '\n') throw std::runtime_error("Invalid aircraft voxel row");
            }
    };
    if (wingsOnly)
    {
        readGrid(parts[1]);
        readGrid(parts[2]);
        file >> std::ws;
        if (file.peek() != std::char_traits<char>::eof()) throw std::runtime_error("Unexpected aircraft blueprint data");
        auto result = fromParts(parts);
        result.stock_ = false;
        return result;
    }

    for (auto& grid : parts) readGrid(grid);
    using Mount = std::optional<glm::vec3>;
    const auto readMount = [&]() -> Mount {
        int index;
        glm::ivec3 cell;
        if (!(file >> index >> cell.x >> cell.y >> cell.z) || index < -1 || index > 6)
            throw std::runtime_error("Invalid aircraft attachment");
        if (index == -1) return std::nullopt;
        return parts[static_cast<std::size_t>(index)].center(cell);
    };
    const auto readDirection = [&] {
        glm::vec3 direction;
        if (!(file >> direction.x >> direction.y >> direction.z) || !unitDirection(direction))
            throw std::runtime_error("Invalid thrust direction");
        return direction;
    };
    const auto seat = readMount();
    const auto engine = readMount();
    const auto thrust = readDirection();
    std::array<Mount, 3> gear;
    for (auto& wheel : gear) wheel = readMount();
    unsigned int steering;
    if (!(file >> steering) || steering >= 8) throw std::runtime_error("Invalid steering wheel flags");
    std::array<std::optional<std::array<glm::vec3, 2>>, 4> hinges;
    for (auto& hinge : hinges)
    {
        const auto first = readMount();
        const auto last = readMount();
        bool reversed;
        if (!(file >> reversed) || first.has_value() != last.has_value()) throw std::runtime_error("Invalid control hinge");
        if (first) hinge = std::array{*first, *last};
    }
    bool useStockEquipment = true;
    auto normal = thrust;
    if (version3)
    {
        int kind;
        if (!(file >> useStockEquipment >> kind) || kind < 0 || kind > 1) throw std::runtime_error("Invalid aircraft equipment");
        normal = readDirection();
    }
    file >> std::ws;
    if (file.peek() != std::char_traits<char>::eof()) throw std::runtime_error("Unexpected aircraft blueprint data");

    auto result = fromParts(parts);
    result.stock_ = false;
    auto& layout = result.layout_;
    const auto frameCell = [&](glm::vec3 point) -> std::optional<glm::ivec3> {
        const auto cell = result.cellAt(point);
        return result.mountable(cell) ? std::optional{cell} : std::nullopt;
    };
    const auto stockWheels = layout.wheels;
    (void)seat; // Designs now need a pilot module.
    if (engine || !useStockEquipment) layout.propellers.clear();
    if (engine)
        if (const auto cell = frameCell(*engine)) layout.propellers.push_back({*cell, normal, thrust});
    layout.wheels.clear();
    for (std::size_t i = 0; i < gear.size(); ++i)
    {
        if (gear[i])
        {
            if (const auto cell = frameCell(*gear[i]))
                layout.wheels.push_back({*cell, 0.95f, (steering & (1u << i)) != 0, true});
        }
        else if (useStockEquipment && i < stockWheels.size())
            layout.wheels.push_back(stockWheels[i]);
    }
    for (std::size_t i = 0; i < hinges.size(); ++i)
        if (hinges[i]) layout.controls[i].hinge = hinges[i];
    return result;
}
