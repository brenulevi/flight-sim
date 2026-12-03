#include "obj_geometry.h"

#include <charconv>
#include <cmath>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <string_view>

namespace
{
    std::size_t faceIndex(std::string_view field, std::size_t count)
    {
        int index = 0;
        const auto end = field.data() + field.size();
        const auto parsed = std::from_chars(field.data(), end, index);
        if (parsed.ec != std::errc{} || parsed.ptr != end || index == 0)
            throw std::runtime_error("Invalid OBJ face index");

        const auto offset = index > 0 ? index - 1 : static_cast<std::ptrdiff_t>(count) + index;
        if (offset < 0 || static_cast<std::size_t>(offset) >= count)
            throw std::runtime_error("OBJ face index is out of range");
        return static_cast<std::size_t>(offset);
    }

    ObjCorner faceCorner(std::string_view token, const ObjGeometry& geometry)
    {
        const auto slash = token.find('/');
        ObjCorner corner{faceIndex(token.substr(0, slash), geometry.positions.size()), {}, {}};
        if (slash == token.npos) return corner;
        token.remove_prefix(slash + 1);
        const auto second = token.find('/');
        const auto texcoord = token.substr(0, second);
        if (!texcoord.empty()) corner.texcoord = faceIndex(texcoord, geometry.texcoords.size());
        if (second != token.npos) corner.normal = faceIndex(token.substr(second + 1), geometry.normals.size());
        return corner;
    }

    float coordinate(std::istream& input)
    {
        float value;
        if (!(input >> value) || !std::isfinite(value)) throw std::runtime_error("Invalid OBJ coordinate");
        return value;
    }
}

ObjGeometry readObj(std::istream& input)
{
    ObjGeometry geometry;
    std::string material;
    for (std::string line; std::getline(input, line);)
    {
        const auto comment = line.find('#');
        if (comment != line.npos) line.resize(comment);
        std::istringstream fields(line);
        std::string directive;
        fields >> directive;
        if (directive == "v") geometry.positions.push_back({coordinate(fields), coordinate(fields), coordinate(fields)});
        else if (directive == "vn") geometry.normals.push_back({coordinate(fields), coordinate(fields), coordinate(fields)});
        else if (directive == "vt")
        {
            const float u = coordinate(fields);
            fields >> std::ws;
            const float v = fields.eof() ? 0.0f : coordinate(fields);
            geometry.texcoords.push_back({u, v});
        }
        else if (directive == "mtllib")
        {
            for (std::string library; fields >> library;) geometry.materialLibraries.emplace_back(library);
        }
        else if (directive == "usemtl")
        {
            if (!(fields >> material)) throw std::runtime_error("Missing OBJ material name");
        }
        else if (directive == "f")
        {
            std::vector<ObjCorner> face;
            for (std::string token; fields >> token;) face.push_back(faceCorner(token, geometry));
            if (face.size() < 3) throw std::runtime_error("OBJ face has fewer than three corners");
            if (geometry.sections.empty() || geometry.sections.back().material != material)
                geometry.sections.push_back({material, {}});
            auto& triangles = geometry.sections.back().triangles;
            for (std::size_t i = 1; i + 1 < face.size(); ++i)
                triangles.insert(triangles.end(), {face.front(), face[i], face[i + 1]});
        }
    }
    if (input.bad()) throw std::runtime_error("Could not read OBJ geometry");
    return geometry;
}

ObjGeometry loadObj(const std::filesystem::path& path)
{
    std::ifstream input(path);
    if (!input) throw std::runtime_error("Cannot open OBJ " + path.string());
    try
    {
        return readObj(input);
    }
    catch (const std::runtime_error& error)
    {
        throw std::runtime_error(path.string() + ": " + error.what());
    }
}
