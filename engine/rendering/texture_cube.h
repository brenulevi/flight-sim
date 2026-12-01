#pragma once

#include <array>
#include <filesystem>
#include <span>

#include <glad/gl.h>

// Face order: +X, -X, +Y, -Y, +Z, -Z. Faces must be equally sized squares.
// Create and destroy with a current OpenGL context, like Texture2D.
class TextureCube
{
public:
    explicit TextureCube(const std::array<std::filesystem::path, 6>& paths);
    TextureCube(GLsizei size, const std::array<std::span<const unsigned char>, 6>& faces);
    ~TextureCube();
    TextureCube(const TextureCube&) = delete;
    TextureCube& operator=(const TextureCube&) = delete;

    void bind(GLuint unit = 0) const;

private:
    void upload(GLsizei size, const std::array<std::span<const unsigned char>, 6>& faces);

    GLuint texture_ = 0;
};
