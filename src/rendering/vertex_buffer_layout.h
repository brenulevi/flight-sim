#pragma once

#include <cstdint>
#include <initializer_list>
#include <span>
#include <vector>

#include <glad/gl.h>

class VertexBufferLayout
{
public:
    struct Attribute
    {
        GLuint location;
        GLint componentCount;
        GLenum type;
        GLboolean normalized;
        std::uintptr_t offset;
    };

    // Stride and offsets are in bytes. The layout owns a copy of the attributes.
    VertexBufferLayout(GLsizei stride, std::initializer_list<Attribute> attributes);

    GLsizei stride() const;
    std::span<const Attribute> attributes() const;

private:
    GLsizei stride_;
    std::vector<Attribute> attributes_;
};
