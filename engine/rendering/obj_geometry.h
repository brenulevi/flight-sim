#pragma once

#include <cstddef>
#include <filesystem>
#include <iosfwd>
#include <optional>
#include <string>
#include <vector>

#include <glm/vec2.hpp>
#include <glm/vec3.hpp>

struct ObjCorner
{
    std::size_t position;
    std::optional<std::size_t> texcoord;
    std::optional<std::size_t> normal;
};

struct ObjSection
{
    std::string material;
    std::vector<ObjCorner> triangles; // Three corners per triangle in face order.
};

struct ObjGeometry
{
    std::vector<glm::vec3> positions;
    std::vector<glm::vec2> texcoords;
    std::vector<glm::vec3> normals;
    std::vector<std::filesystem::path> materialLibraries;
    std::vector<ObjSection> sections;
};

// CPU geometry for OBJ meshes with triangles or convex polygon faces.
ObjGeometry readObj(std::istream& input);
ObjGeometry loadObj(const std::filesystem::path& path);
