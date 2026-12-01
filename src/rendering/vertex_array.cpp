#include "vertex_array.h"

#include "index_buffer.h"
#include "vertex_buffer.h"
#include "vertex_buffer_layout.h"

VertexArray::VertexArray()
{
    glGenVertexArrays(1, &array_);
}

VertexArray::~VertexArray()
{
    glDeleteVertexArrays(1, &array_);
}

void VertexArray::bind() const
{
    glBindVertexArray(array_);
}

void VertexArray::addVertexBuffer(const VertexBuffer& vertexBuffer, const VertexBufferLayout& layout) const
{
    bind();
    vertexBuffer.bind();
    for (const auto& attribute : layout.attributes())
    {
        glVertexAttribPointer(attribute.location, attribute.componentCount, attribute.type,
                              attribute.normalized, layout.stride(),
                              reinterpret_cast<const void*>(attribute.offset));
        glEnableVertexAttribArray(attribute.location);
    }
}

void VertexArray::setIndexBuffer(const IndexBuffer& indexBuffer) const
{
    bind();
    indexBuffer.bind();
}
