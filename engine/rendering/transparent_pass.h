#pragma once

#include <glad/gl.h>

// Preserve depth and blend state when reusable UI/particle renderers are called directly.
class TransparentPass
{
public:
    explicit TransparentPass(bool depthTest)
    {
        depth_ = glIsEnabled(GL_DEPTH_TEST); blend_ = glIsEnabled(GL_BLEND);
        culling_ = glIsEnabled(GL_CULL_FACE);
        glGetBooleanv(GL_DEPTH_WRITEMASK,&writes_);
        const GLenum names[]{GL_BLEND_SRC_RGB,GL_BLEND_DST_RGB,GL_BLEND_SRC_ALPHA,GL_BLEND_DST_ALPHA,
                             GL_BLEND_EQUATION_RGB,GL_BLEND_EQUATION_ALPHA};
        for (int i=0;i<6;++i) glGetIntegerv(names[i],&blendState_[i]);
        if (depthTest) glEnable(GL_DEPTH_TEST); else glDisable(GL_DEPTH_TEST);
        glDepthMask(GL_FALSE);
        glDisable(GL_CULL_FACE);
        glEnable(GL_BLEND);
        glBlendEquation(GL_FUNC_ADD);
        glBlendFunc(GL_SRC_ALPHA,GL_ONE_MINUS_SRC_ALPHA);
    }
    ~TransparentPass()
    {
        if (depth_) glEnable(GL_DEPTH_TEST); else glDisable(GL_DEPTH_TEST);
        if (blend_) glEnable(GL_BLEND); else glDisable(GL_BLEND);
        glDepthMask(writes_);
        if (culling_) glEnable(GL_CULL_FACE); else glDisable(GL_CULL_FACE);
        glBlendFuncSeparate(blendState_[0],blendState_[1],blendState_[2],blendState_[3]);
        glBlendEquationSeparate(blendState_[4],blendState_[5]);
    }
    TransparentPass(const TransparentPass&) = delete;
    TransparentPass& operator=(const TransparentPass&) = delete;

private:
    GLboolean depth_,blend_,writes_,culling_;
    GLint blendState_[6];
};
