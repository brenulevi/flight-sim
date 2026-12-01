#include "texture_cube.h"

#include <cstdint>
#include <stdexcept>

#include "image_data.h"

TextureCube::TextureCube(const std::array<std::filesystem::path, 6>& paths)
{
    std::array<ImageData, 6> images;
    std::array<std::span<const unsigned char>, 6> faces;
    for (std::size_t i = 0; i < paths.size(); ++i)
    {
        images[i] = loadImage(paths[i]);
        if (images[i].width != images[i].height || images[i].width != images[0].width)
        {
            throw std::invalid_argument("Cubemap faces must be equally sized squares");
        }
        faces[i] = images[i].pixels;
    }
    upload(images[0].width, faces);
}

TextureCube::TextureCube(GLsizei size, const std::array<std::span<const unsigned char>, 6>& faces)
{
    upload(size, faces);
}

TextureCube::~TextureCube()
{
    glDeleteTextures(1, &texture_);
}

void TextureCube::bind(GLuint unit) const
{
    glActiveTexture(GL_TEXTURE0 + unit);
    glBindTexture(GL_TEXTURE_CUBE_MAP, texture_);
}

void TextureCube::upload(GLsizei size, const std::array<std::span<const unsigned char>, 6>& faces)
{
    const auto bytes = static_cast<std::uint64_t>(size) * static_cast<std::uint64_t>(size) * 4;
    for (const auto face : faces)
    {
        if (size <= 0 || bytes != face.size())
        {
            throw std::invalid_argument("Cubemap faces require square, tightly packed RGBA8 pixels");
        }
    }
    GLint maximum = 0;
    glGetIntegerv(GL_MAX_CUBE_MAP_TEXTURE_SIZE, &maximum);
    if (size > maximum) throw std::length_error("Cubemap exceeds the OpenGL size limit");

    GLint previousTexture = 0;
    GLint previousBuffer = 0;
    glGetIntegerv(GL_TEXTURE_BINDING_CUBE_MAP, &previousTexture);
    glGetIntegerv(GL_PIXEL_UNPACK_BUFFER_BINDING, &previousBuffer);
    glBindBuffer(GL_PIXEL_UNPACK_BUFFER, 0);
    const std::array<GLenum, 4> parameters{
        GL_UNPACK_ALIGNMENT, GL_UNPACK_ROW_LENGTH, GL_UNPACK_SKIP_ROWS, GL_UNPACK_SKIP_PIXELS};
    std::array<GLint, 4> previous;
    for (std::size_t i = 0; i < parameters.size(); ++i)
    {
        glGetIntegerv(parameters[i], &previous[i]);
        glPixelStorei(parameters[i], i == 0 ? 1 : 0);
    }
    glGenTextures(1, &texture_);
    glBindTexture(GL_TEXTURE_CUBE_MAP, texture_);
    bool uploaded = texture_ != 0;
    for (std::size_t i = 0; i < faces.size(); ++i)
    {
        const GLenum face = GL_TEXTURE_CUBE_MAP_POSITIVE_X + static_cast<GLenum>(i);
        glTexImage2D(face, 0, GL_RGBA8, size, size, 0, GL_RGBA, GL_UNSIGNED_BYTE, faces[i].data());
        GLint uploadedSize = 0;
        glGetTexLevelParameteriv(face, 0, GL_TEXTURE_WIDTH, &uploadedSize);
        uploaded &= uploadedSize == size;
    }
    glTexParameteri(GL_TEXTURE_CUBE_MAP, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_CUBE_MAP, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_CUBE_MAP, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_CUBE_MAP, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_CUBE_MAP, GL_TEXTURE_WRAP_R, GL_CLAMP_TO_EDGE);
    glBindTexture(GL_TEXTURE_CUBE_MAP, static_cast<GLuint>(previousTexture));
    glBindBuffer(GL_PIXEL_UNPACK_BUFFER, static_cast<GLuint>(previousBuffer));
    for (std::size_t i = 0; i < parameters.size(); ++i) glPixelStorei(parameters[i], previous[i]);
    if (!uploaded)
    {
        glDeleteTextures(1, &texture_);
        texture_ = 0;
        throw std::runtime_error("Could not upload cubemap to OpenGL");
    }
}
