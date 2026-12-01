#pragma once

#include <glad/gl.h>

class VertexBuffer
{
public:
    VertexBuffer(const void* data, GLsizeiptr size, GLenum usage = GL_STATIC_DRAW);
    ~VertexBuffer();

    VertexBuffer(const VertexBuffer&) = delete;
    VertexBuffer& operator=(const VertexBuffer&) = delete;

    void bind() const;

private:
    GLuint buffer_;
};
