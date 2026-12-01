#pragma once

#include <cstddef>
#include <span>

#include "index_buffer.h"
#include "vertex_array.h"
#include "vertex_buffer.h"

class Mesh
{
public:
    // The VAO records the layout during construction.
    Mesh(std::span<const std::byte> vertices, std::span<const unsigned int> indices,
         const VertexBufferLayout& layout);

    void bind() const;
    GLsizei indexCount() const;

private:
    VertexBuffer vertexBuffer_;
    IndexBuffer indexBuffer_;
    VertexArray vertexArray_;
};
