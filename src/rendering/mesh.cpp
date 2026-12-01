#include "mesh.h"

Mesh::Mesh(std::span<const std::byte> vertices, std::span<const unsigned int> indices,
           const VertexBufferLayout& layout)
    : vertexBuffer_(vertices.data(), static_cast<GLsizeiptr>(vertices.size_bytes())),
      indexBuffer_(indices)
{
    vertexArray_.addVertexBuffer(vertexBuffer_, layout);
    vertexArray_.setIndexBuffer(indexBuffer_);
}

void Mesh::bind() const
{
    vertexArray_.bind();
}

GLsizei Mesh::indexCount() const
{
    return indexBuffer_.count();
}
