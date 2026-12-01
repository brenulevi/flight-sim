#pragma once

#include <filesystem>
#include <span>

#include <glad/gl.h>

// Create, bind, and destroy textures with a current OpenGL context.
class Texture2D
{
public:
    explicit Texture2D(const std::filesystem::path& path);
    explicit Texture2D(std::span<const unsigned char> encodedImage);

    // Pixels are tightly packed RGBA8. Upload preserves the input row order.
    Texture2D(GLsizei width, GLsizei height, std::span<const unsigned char> pixels);
    ~Texture2D();

    Texture2D(const Texture2D&) = delete;
    Texture2D& operator=(const Texture2D&) = delete;

    // Activates and binds to a zero-based texture unit.
    void bind(GLuint unit = 0) const;
    GLsizei width() const;
    GLsizei height() const;

private:
    void upload(GLsizei width, GLsizei height, const unsigned char* pixels);

    GLuint texture_ = 0;
    GLsizei width_ = 0;
    GLsizei height_ = 0;
};
