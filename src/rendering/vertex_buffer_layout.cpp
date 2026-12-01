#include "vertex_buffer_layout.h"

VertexBufferLayout::VertexBufferLayout(GLsizei stride, std::initializer_list<Attribute> attributes)
    : stride_(stride), attributes_(attributes)
{
}

GLsizei VertexBufferLayout::stride() const
{
    return stride_;
}

std::span<const VertexBufferLayout::Attribute> VertexBufferLayout::attributes() const
{
    return attributes_;
}
