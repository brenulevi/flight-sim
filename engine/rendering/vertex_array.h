#pragma once

#include <glad/gl.h>

class IndexBuffer;
class VertexBuffer;
class VertexBufferLayout;

class VertexArray
{
public:
    VertexArray();
    ~VertexArray();

    VertexArray(const VertexArray&) = delete;
    VertexArray& operator=(const VertexArray&) = delete;

    void bind() const;

    // Binds this array and applies the layout to the vertex buffer.
    void addVertexBuffer(const VertexBuffer& vertexBuffer, const VertexBufferLayout& layout) const;

    // Binds this array and attaches the index buffer to it.
    void setIndexBuffer(const IndexBuffer& indexBuffer) const;

private:
    GLuint array_ = 0;
};
