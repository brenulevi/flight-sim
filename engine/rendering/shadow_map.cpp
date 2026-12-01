#include "shadow_map.h"

#include <stdexcept>

ShadowMap::ShadowMap(Type type, GLsizei size)
    : type_(type), target_(type == Type::Cube ? GL_TEXTURE_CUBE_MAP : GL_TEXTURE_2D), size_(size)
{
    GLint maximum = 0;
    glGetIntegerv(type == Type::Cube ? GL_MAX_CUBE_MAP_TEXTURE_SIZE : GL_MAX_TEXTURE_SIZE, &maximum);
    if (size <= 0 || size > maximum) throw std::invalid_argument("Shadow resolution exceeds the OpenGL size limit");
    GLint previousTexture = 0;
    GLint previousUnpackBuffer = 0;
    GLint previousDrawFramebuffer = 0;
    GLint previousReadFramebuffer = 0;
    glGetIntegerv(type == Type::Cube ? GL_TEXTURE_BINDING_CUBE_MAP : GL_TEXTURE_BINDING_2D, &previousTexture);
    glGetIntegerv(GL_PIXEL_UNPACK_BUFFER_BINDING, &previousUnpackBuffer);
    glGetIntegerv(GL_DRAW_FRAMEBUFFER_BINDING, &previousDrawFramebuffer);
    glGetIntegerv(GL_READ_FRAMEBUFFER_BINDING, &previousReadFramebuffer);

    glGenTextures(1, &texture_);
    glBindTexture(target_, texture_);
    glBindBuffer(GL_PIXEL_UNPACK_BUFFER, 0);
    const GLenum firstFace = type == Type::Cube ? GL_TEXTURE_CUBE_MAP_POSITIVE_X : GL_TEXTURE_2D;
    const GLuint faceCount = type == Type::Cube ? 6 : 1;
    for (GLuint face = 0; face < faceCount; ++face)
    {
        glTexImage2D(firstFace + face, 0, GL_DEPTH_COMPONENT24, size, size, 0,
                     GL_DEPTH_COMPONENT, GL_UNSIGNED_INT, nullptr);
    }
    glTexParameteri(target_, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    glTexParameteri(target_, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
    glTexParameteri(target_, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(target_, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    if (type == Type::Cube)
    {
        glTexParameteri(target_, GL_TEXTURE_WRAP_R, GL_CLAMP_TO_EDGE);
    }

    glGenFramebuffers(1, &framebuffer_);
    glBindFramebuffer(GL_FRAMEBUFFER, framebuffer_);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, firstFace, texture_, 0);
    glDrawBuffer(GL_NONE);
    glReadBuffer(GL_NONE);
    const GLenum status = glCheckFramebufferStatus(GL_FRAMEBUFFER);

    glBindFramebuffer(GL_DRAW_FRAMEBUFFER, static_cast<GLuint>(previousDrawFramebuffer));
    glBindFramebuffer(GL_READ_FRAMEBUFFER, static_cast<GLuint>(previousReadFramebuffer));
    glBindBuffer(GL_PIXEL_UNPACK_BUFFER, static_cast<GLuint>(previousUnpackBuffer));
    glBindTexture(target_, static_cast<GLuint>(previousTexture));

    if (framebuffer_ == 0 || texture_ == 0 || status != GL_FRAMEBUFFER_COMPLETE)
    {
        glDeleteFramebuffers(1, &framebuffer_);
        glDeleteTextures(1, &texture_);
        throw std::runtime_error("Could not create a complete shadow framebuffer");
    }
}

ShadowMap::~ShadowMap()
{
    glDeleteFramebuffers(1, &framebuffer_);
    glDeleteTextures(1, &texture_);
}

void ShadowMap::beginPass(GLuint face) const
{
    glBindFramebuffer(GL_DRAW_FRAMEBUFFER, framebuffer_);
    if (type_ == Type::Cube)
    {
        glFramebufferTexture2D(GL_DRAW_FRAMEBUFFER, GL_DEPTH_ATTACHMENT,
                               GL_TEXTURE_CUBE_MAP_POSITIVE_X + face, texture_, 0);
    }
    glViewport(0, 0, size_, size_);
    glClear(GL_DEPTH_BUFFER_BIT);
}

void ShadowMap::bind(GLuint unit) const
{
    glActiveTexture(GL_TEXTURE0 + unit);
    glBindTexture(target_, texture_);
}
