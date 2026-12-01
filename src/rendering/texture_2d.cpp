#include "texture_2d.h"

#include <cstdint>
#include <fstream>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#define STBI_NO_STDIO
#define STB_IMAGE_IMPLEMENTATION
#include <stb_image.h>

namespace
{
    std::vector<unsigned char> readImageFile(const std::filesystem::path& path)
    {
        std::ifstream file(path, std::ios::binary | std::ios::ate);
        if (!file)
        {
            throw std::runtime_error("Could not open texture file: " + path.string());
        }

        const std::streamoff size = file.tellg();
        if (size <= 0 || size > std::numeric_limits<int>::max())
        {
            throw std::runtime_error("Texture file is empty or has an unsupported size: " + path.string());
        }

        std::vector<unsigned char> bytes(static_cast<std::size_t>(size));
        file.seekg(0);
        if (!file.read(reinterpret_cast<char*>(bytes.data()), static_cast<std::streamsize>(size)))
        {
            throw std::runtime_error("Could not read texture file: " + path.string());
        }
        return bytes;
    }
}

Texture2D::Texture2D(const std::filesystem::path& path)
    : Texture2D(readImageFile(path))
{
}

Texture2D::Texture2D(std::span<const unsigned char> encodedImage)
{
    if (encodedImage.empty() || !std::in_range<int>(encodedImage.size()))
    {
        throw std::invalid_argument("Encoded texture data is empty or has an unsupported size");
    }

    int width = 0;
    int height = 0;
    const std::unique_ptr<stbi_uc, decltype(&stbi_image_free)> pixels(
        stbi_load_from_memory(encodedImage.data(), static_cast<int>(encodedImage.size()),
                              &width, &height, nullptr, STBI_rgb_alpha),
        stbi_image_free);
    if (!pixels)
    {
        const char* reason = stbi_failure_reason();
        throw std::runtime_error(std::string("Could not decode texture image: ") +
                                 (reason ? reason : "unknown format or invalid data"));
    }

    upload(width, height, pixels.get());
}

Texture2D::Texture2D(GLsizei width, GLsizei height, std::span<const unsigned char> pixels)
{
    if (width <= 0 || height <= 0 ||
        static_cast<std::uint64_t>(width) * static_cast<std::uint64_t>(height) * 4 != pixels.size())
    {
        throw std::invalid_argument("RGBA8 texture data must match positive width and height");
    }

    upload(width, height, pixels.data());
}

Texture2D::~Texture2D()
{
    glDeleteTextures(1, &texture_);
}

void Texture2D::bind(GLuint unit) const
{
    glActiveTexture(GL_TEXTURE0 + unit);
    glBindTexture(GL_TEXTURE_2D, texture_);
}

GLsizei Texture2D::width() const
{
    return width_;
}

GLsizei Texture2D::height() const
{
    return height_;
}

void Texture2D::upload(GLsizei width, GLsizei height, const unsigned char* pixels)
{
    GLint maxSize = 0;
    glGetIntegerv(GL_MAX_TEXTURE_SIZE, &maxSize);
    if (width > maxSize || height > maxSize)
    {
        throw std::length_error("Texture dimensions exceed the OpenGL limit");
    }

    glGenTextures(1, &texture_);
    if (texture_ == 0)
    {
        throw std::runtime_error("Could not create an OpenGL texture");
    }

    GLint previousTexture = 0;
    GLint previousUnpackBuffer = 0;
    glGetIntegerv(GL_TEXTURE_BINDING_2D, &previousTexture);
    glGetIntegerv(GL_PIXEL_UNPACK_BUFFER_BINDING, &previousUnpackBuffer);
    glBindBuffer(GL_PIXEL_UNPACK_BUFFER, 0);

    struct UnpackParameter
    {
        GLenum name;
        GLint uploadValue;
        GLint previousValue = 0;
    };
    UnpackParameter unpackParameters[] = {
        {GL_UNPACK_ALIGNMENT, 1}, {GL_UNPACK_ROW_LENGTH, 0},
        {GL_UNPACK_SKIP_ROWS, 0}, {GL_UNPACK_SKIP_PIXELS, 0},
    };
    for (auto& parameter : unpackParameters)
    {
        glGetIntegerv(parameter.name, &parameter.previousValue);
        glPixelStorei(parameter.name, parameter.uploadValue);
    }

    glBindTexture(GL_TEXTURE_2D, texture_);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, width, height, 0, GL_RGBA, GL_UNSIGNED_BYTE, pixels);

    GLint uploadedWidth = 0;
    glGetTexLevelParameteriv(GL_TEXTURE_2D, 0, GL_TEXTURE_WIDTH, &uploadedWidth);

    glBindTexture(GL_TEXTURE_2D, static_cast<GLuint>(previousTexture));
    glBindBuffer(GL_PIXEL_UNPACK_BUFFER, static_cast<GLuint>(previousUnpackBuffer));
    for (const auto& parameter : unpackParameters)
    {
        glPixelStorei(parameter.name, parameter.previousValue);
    }

    if (uploadedWidth != width)
    {
        glDeleteTextures(1, &texture_);
        throw std::runtime_error("Could not upload texture to OpenGL");
    }

    width_ = width;
    height_ = height;
}
