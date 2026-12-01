#include "index_buffer.h"

IndexBuffer::IndexBuffer(std::span<const unsigned int> indices, GLenum usage)
    : count_(static_cast<GLsizei>(indices.size()))
{
    glGenBuffers(1, &buffer_);
    glBindBuffer(GL_ARRAY_BUFFER, buffer_);
    glBufferData(GL_ARRAY_BUFFER, static_cast<GLsizeiptr>(indices.size_bytes()),
                 indices.data(), usage);
}

IndexBuffer::~IndexBuffer()
{
    glDeleteBuffers(1, &buffer_);
}

void IndexBuffer::bind() const
{
    glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, buffer_);
}

GLsizei IndexBuffer::count() const
{
    return count_;
}
