#include "aircraft_blueprint.h"

#include <cmath>
#include <fstream>
#include <stdexcept>
#include <string>
#include <glm/common.hpp>
#include <glm/geometric.hpp>

#include "aircraft_structure.h"

namespace
{
    bool wingSide(std::size_t part, float x)
    {
        return (part != 1 && part != 2 && part != 3 && part != 4) || (x > 0) == (part == 2 || part == 4);
    }

    glm::ivec3 cellAtPoint(const VoxelGrid& grid, glm::vec3 point)
    {
        return glm::ivec3(glm::floor((point - grid.origin()) / grid.cellSize()));
    }

    void writeAttachment(std::ostream& out, const std::optional<AircraftAttachment>& mount)
    {
        if (!mount) out << "-1 0 0 0\n";
        else out << mount->part << ' ' << mount->cell.x << ' ' << mount->cell.y << ' ' << mount->cell.z << '\n';
    }

    void writeGrid(std::ostream& file, const VoxelGrid& grid)
    {
        const auto size = grid.size();
        for (int z = 0; z < size.z; ++z)
            for (int y = 0; y < size.y; ++y)
            {
                for (int x = 0; x < size.x; ++x)
                    file.put(static_cast<char>('0' + grid.get({x, y, z})));
                file.put('\n');
            }
    }

    void readGrid(std::istream& file, VoxelGrid& grid)
    {
        const auto size = grid.size();
        char voxel;
        for (int z = 0; z < size.z; ++z)
            for (int y = 0; y < size.y; ++y)
            {
                for (int x = 0; x < size.x; ++x)
                {
                    if (!file.get(voxel) || voxel < '0' || voxel >= '0' + static_cast<int>(AirplaneMesh::palette.size()))
                        throw std::runtime_error("Invalid aircraft voxel");
                    grid.set({x, y, z}, static_cast<std::uint8_t>(voxel - '0'));
                }
                if (!file.get(voxel) || voxel != '\n') throw std::runtime_error("Invalid aircraft voxel row");
            }
    }

    bool validDirection(glm::vec3 direction)
    {
        return glm::dot(direction, direction) == 1.0f &&
               glm::all(glm::equal(direction, glm::round(direction)));
    }
}

const std::array<VoxelGrid, AircraftLayout::partCount>& AircraftBlueprint::stockParts()
{
    static const auto parts = AirplaneMesh::voxelParts();
    return parts;
}

AircraftBlueprint::AircraftBlueprint()
{
    for (std::size_t part = 0; part < parts_.size(); ++part)
    {
        // Preserve the wing grid dimensions for saved wing-only designs.
        const glm::ivec3 padding = part == 1 || part == 2 ? glm::ivec3{10, 2, 10} : glm::ivec3{10, 8, 10};
        const auto& stock = stockParts()[part];
        const auto size = stock.size();
        auto& grid = parts_[part];
        grid = VoxelGrid(stock.origin() - glm::vec3(padding) * stock.cellSize(), size + padding * 2, stock.cellSize());
        for (int z = 0; z < size.z; ++z)
            for (int y = 0; y < size.y; ++y)
                for (int x = 0; x < size.x; ++x)
                {
                    const glm::ivec3 cell{x, y, z};
                    grid.set(cell + padding, stock.get(cell));
                }
    }
}

glm::ivec3 AircraftBlueprint::cellAt(std::size_t index, glm::vec3 position) const
{
    return cellAtPoint(part(index), position);
}

AircraftBlueprint AircraftBlueprint::blank()
{
    AircraftBlueprint blueprint;
    for (auto& grid : blueprint.parts_) grid.clear();
    blueprint.layout_.useStockEquipment = false;
    blueprint.layout_.steerableGear = 0;
    return blueprint;
}

glm::vec3 AircraftBlueprint::mountPoint(AircraftAttachment mount) const
{
    return part(mount.part).center(mount.cell);
}

bool AircraftBlueprint::inBounds(AircraftAttachment mount) const
{
    return mount.part < parts_.size() &&
           glm::all(glm::greaterThanEqual(mount.cell, glm::ivec3{0})) &&
           glm::all(glm::lessThan(mount.cell, parts_[mount.part].size()));
}

bool AircraftBlueprint::canPlace(std::size_t index, glm::ivec3 cell, std::optional<std::size_t> ignoredPart) const
{
    const auto position = part(index).center(cell);
    if (!wingSide(index, position.x)) return false;
    const auto& stock = stockParts()[index];
    const bool originalCell = stock.get(cellAtPoint(stock, position)) != 0;
    for (std::size_t other = 0; other < parts_.size(); ++other)
    {
        if (other == index || other == ignoredPart || !part(other).get(cellAt(other, position))) continue;
        const auto& otherStock = stockParts()[other];
        // The stock model shares a few interface voxels between parts.
        if (!originalCell || !otherStock.get(cellAtPoint(otherStock, position))) return false;
    }
    return true;
}

bool AircraftBlueprint::canSetPartVoxel(std::size_t index, glm::ivec3 cell, std::uint8_t material) const
{
    if (!inBounds({index, cell}) || material >= AirplaneMesh::palette.size()) return false;
    const auto current = part(index).get(cell);
    return current != material && (!material || current || canPlace(index, cell, std::nullopt));
}

bool AircraftBlueprint::setPartVoxel(std::size_t index, glm::ivec3 cell, std::uint8_t material)
{
    if (!canSetPartVoxel(index, cell, material)) return false;
    parts_[index].set(cell, material);
    return true;
}

bool AircraftBlueprint::moveVoxel(AircraftAttachment source, std::size_t destination)
{
    if (!inBounds(source) || destination >= parts_.size() || source.part == destination) return false;
    const auto material = part(source.part).get(source.cell);
    const auto cell = cellAt(destination, mountPoint(source));
    if (!material || !inBounds({destination, cell}) || part(destination).get(cell) ||
        !canPlace(destination, cell, source.part)) return false;
    parts_[destination].set(cell, material);
    parts_[source.part].set(source.cell, 0);
    return true;
}

bool AircraftBlueprint::assignBox(AircraftAttachment first, AircraftAttachment last, std::size_t destination)
{
    if (!inBounds(first) || !inBounds(last) || destination >= parts_.size()) return false;
    const auto a = mountPoint(first), b = mountPoint(last);
    const auto low = glm::min(a, b), high = glm::max(a, b);
    auto edited = *this;
    bool changed = false;
    for (std::size_t partIndex = 0; partIndex < parts_.size(); ++partIndex)
    {
        if (partIndex == destination) continue;
        const auto& grid = part(partIndex);
        const auto begin = glm::max(cellAt(partIndex, low), glm::ivec3{0});
        const auto end = glm::min(cellAt(partIndex, high), grid.size() - 1);
        for (int z = begin.z; z <= end.z; ++z)
            for (int y = begin.y; y <= end.y; ++y)
                for (int x = begin.x; x <= end.x; ++x)
                {
                    const glm::ivec3 cell{x, y, z};
                    if (!grid.get(cell)) continue;
                    if (!edited.moveVoxel({partIndex, cell}, destination)) return false;
                    changed = true;
                }
    }
    if (changed) *this = std::move(edited);
    return changed;
}

bool AircraftBlueprint::setSeat(AircraftAttachment mount)
{
    if (mount.part != 0 || !part(0).get(mount.cell)) return false;
    layout_.seat = mount;
    return true;
}

bool AircraftBlueprint::setEngine(AircraftAttachment mount, glm::vec3 direction)
{
    if (mount.part > 2 || !part(mount.part).get(mount.cell) || !validDirection(direction)) return false;
    layout_.engine = mount;
    layout_.thrustDirection = direction;
    layout_.engineMountNormal = direction;
    return true;
}

bool AircraftBlueprint::reverseEngineThrust()
{
    if (!layout_.engine) return false;
    layout_.thrustDirection = -layout_.thrustDirection;
    return true;
}

bool AircraftBlueprint::setGear(std::size_t wheel, AircraftAttachment mount)
{
    if (wheel >= layout_.gear.size() || mount.part > 2 || !part(mount.part).get(mount.cell)) return false;
    layout_.gear[wheel] = mount;
    return true;
}

std::optional<glm::vec3> AircraftBlueprint::wheelHub(std::size_t wheel) const
{
    const auto& mount = layout_.gear.at(wheel);
    if (!mount) return layout_.useStockEquipment ? std::optional{LandingGear::hubs[wheel]} : std::nullopt;
    if (!part(mount->part).get(mount->cell)) return {};
    return mountPoint(*mount) - glm::vec3{0, LandingGear::mountDrop, 0};
}

bool AircraftBlueprint::toggleGearSteering(std::size_t wheel)
{
    if (wheel >= layout_.gear.size()) return false;
    layout_.steerableGear ^= 1u << wheel;
    return true;
}

bool AircraftBlueprint::setHinge(std::size_t control, ControlHinge hinge)
{
    if (control >= layout_.hinges.size()) return false;
    const auto parent = AircraftLayout::controlParents[control];
    if (hinge.first.part != parent || hinge.last.part != parent || hinge.first.cell == hinge.last.cell ||
        !part(parent).get(hinge.first.cell) || !part(parent).get(hinge.last.cell)) return false;
    layout_.hinges[control] = hinge;
    return true;
}

bool AircraftBlueprint::reverseHinge(std::size_t control)
{
    if (control >= layout_.hinges.size() || !layout_.hinges[control]) return false;
    auto& hinge = *layout_.hinges[control];
    hinge.reversed = !hinge.reversed;
    return true;
}

bool AircraftBlueprint::flightReady() const
{
    if (!parts_[0].count() || (!parts_[1].count() && !parts_[2].count())) return false;
    if (layout_.seat && !part(0).get(layout_.seat->cell)) return false;
    AircraftStructure structure(this);
    return structure.separate().empty();
}

void AircraftBlueprint::save(const std::filesystem::path& path) const
{
    auto temporary = path;
    temporary += ".tmp";
    try
    {
        std::ofstream file(temporary, std::ios::binary);
        file.exceptions(std::ios::badbit | std::ios::failbit);
        file << "MINEFLIGHT-AIRCRAFT 3\n";
        for (const auto& grid : parts_) writeGrid(file, grid);
        writeAttachment(file, layout_.seat);
        writeAttachment(file, layout_.engine);
        file << layout_.thrustDirection.x << ' ' << layout_.thrustDirection.y << ' ' << layout_.thrustDirection.z << '\n';
        for (const auto& wheel : layout_.gear) writeAttachment(file, wheel);
        file << layout_.steerableGear << '\n';
        for (const auto& hinge : layout_.hinges)
        {
            writeAttachment(file, hinge ? std::optional{hinge->first} : std::nullopt);
            writeAttachment(file, hinge ? std::optional{hinge->last} : std::nullopt);
            file << (hinge && hinge->reversed) << '\n';
        }
        file << layout_.useStockEquipment << ' ' << static_cast<int>(layout_.engineKind) << '\n';
        const auto normal = layout_.engineMountNormal;
        file << normal.x << ' ' << normal.y << ' ' << normal.z << '\n';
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
    AircraftBlueprint blueprint;
    std::ifstream file(path, std::ios::binary);
    std::string header;
    char character;
    while (header.size() < 32 && file.get(character) && character != '\n') header.push_back(character);
    if (header == "MINEFLIGHT-WINGS 1")
    {
        readGrid(file, blueprint.parts_[1]);
        readGrid(file, blueprint.parts_[2]);
    }
    else if (header == "MINEFLIGHT-AIRCRAFT 2" || header == "MINEFLIGHT-AIRCRAFT 3")
    {
        for (auto& part : blueprint.parts_) readGrid(file, part);
        const auto readMount = [&](std::size_t maxPart) -> std::optional<AircraftAttachment> {
            int index;
            glm::ivec3 cell;
            if (!(file >> index >> cell.x >> cell.y >> cell.z) || index < -1 || index > static_cast<int>(maxPart))
                throw std::runtime_error("Invalid aircraft attachment");
            if (index == -1) return std::nullopt;
            const AircraftAttachment mount{static_cast<std::size_t>(index), cell};
            if (!blueprint.inBounds(mount)) throw std::runtime_error("Aircraft attachment is outside the build volume");
            return mount;
        };
        auto& layout = blueprint.layout_;
        layout.seat = readMount(0);
        layout.engine = readMount(2);
        auto& direction = layout.thrustDirection;
        if (!(file >> direction.x >> direction.y >> direction.z) || !validDirection(direction))
            throw std::runtime_error("Invalid thrust direction");
        layout.engineMountNormal = direction;
        for (auto& wheel : layout.gear) wheel = readMount(2);
        if (!(file >> layout.steerableGear) || layout.steerableGear >= (1u << layout.gear.size()))
            throw std::runtime_error("Invalid steering wheel flags");
        for (std::size_t i = 0; i < layout.hinges.size(); ++i)
        {
            const auto parent = AircraftLayout::controlParents[i];
            const auto first = readMount(parent);
            const auto last = readMount(parent);
            bool reversed;
            if (!(file >> reversed) || first.has_value() != last.has_value() ||
                (first && (first->part != parent || last->part != parent || first->cell == last->cell)))
                throw std::runtime_error("Invalid control hinge");
            if (first) layout.hinges[i] = ControlHinge{*first, *last, reversed};
        }
        if (header == "MINEFLIGHT-AIRCRAFT 3")
        {
            int kind;
            if (!(file >> layout.useStockEquipment >> kind) || kind < 0 || kind > static_cast<int>(EngineKind::jet))
                throw std::runtime_error("Invalid aircraft equipment");
            layout.engineKind = static_cast<EngineKind>(kind);
            auto& normal = layout.engineMountNormal;
            if (!(file >> normal.x >> normal.y >> normal.z) || !validDirection(normal))
                throw std::runtime_error("Invalid engine mount normal");
        }
        file >> std::ws;
    }
    else throw std::runtime_error("Invalid aircraft blueprint header");

    if (file.peek() != std::char_traits<char>::eof()) throw std::runtime_error("Unexpected aircraft blueprint data");
    for (std::size_t i = 0; i < blueprint.parts_.size(); ++i)
    {
        const auto& grid = blueprint.part(i);
        const auto size = grid.size();
        for (int z = 0; z < size.z; ++z)
            for (int y = 0; y < size.y; ++y)
                for (int x = 0; x < size.x; ++x)
                {
                    const glm::ivec3 cell{x, y, z};
                    if (grid.get(cell) && !blueprint.canPlace(i, cell, std::nullopt))
                        throw std::runtime_error("Aircraft blueprint contains overlapping parts");
                }
    }
    return blueprint;
}
