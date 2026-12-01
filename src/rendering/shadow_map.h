#pragma once

#include <glad/gl.h>

class ShadowMap
{
public:
    enum class Type { Planar, Cube };

    ShadowMap(Type type, GLsizei size);
    ~ShadowMap();

    ShadowMap(const ShadowMap&) = delete;
    ShadowMap& operator=(const ShadowMap&) = delete;

    // Selects a cubemap face in OpenGL order when using a cube map.
    void beginPass(GLuint face = 0) const;
    void bind(GLuint unit) const;

private:
    Type type_;
    GLenum target_;
    GLsizei size_;
    GLuint framebuffer_ = 0;
    GLuint texture_ = 0;
};
