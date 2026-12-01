#pragma once

#include <span>

#include <glad/gl.h>

class IndexBuffer
{
public:
    // Uploads the indices during construction.
    IndexBuffer(std::span<const unsigned int> indices, GLenum usage = GL_STATIC_DRAW);
    ~IndexBuffer();

    IndexBuffer(const IndexBuffer&) = delete;
    IndexBuffer& operator=(const IndexBuffer&) = delete;

    void bind() const;
    GLsizei count() const;
private:
    GLuint buffer_;
    GLsizei count_;
};
