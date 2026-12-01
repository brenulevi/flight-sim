#include "vertex_buffer.h"

VertexBuffer::VertexBuffer(const void* data, GLsizeiptr size, GLenum usage)
{
    glGenBuffers(1, &buffer_);
    glBindBuffer(GL_ARRAY_BUFFER, buffer_);
    glBufferData(GL_ARRAY_BUFFER, size, data, usage);
}

VertexBuffer::~VertexBuffer()
{
    glDeleteBuffers(1, &buffer_);
}

void VertexBuffer::bind() const
{
    glBindBuffer(GL_ARRAY_BUFFER, buffer_);
}
