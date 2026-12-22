// Context capabilities and the extension entry points (resolved with eglGetProcAddress).
#pragma once
#include <string>

#include "render/gl/gl.h"

namespace trike::gl {

struct Caps {
    int major = 0, minor = 0;
    std::string version, renderer;
    int maxTextureSize = 0, max3DTextureSize = 0, maxArrayLayers = 0;
    int maxUniformBlockSize = 0, maxTextureUnits = 0, maxSamples = 0;
    float maxAnisotropy = 1.0f;
    bool colorBufferHalfFloat = false;  // RGBA16F renderable
    bool colorBufferFloat = false;      // R11F_G11F_B10F, RGBA32F, ... renderable
    bool textureFloatLinear = false;
    bool timerQuery = false;            // EXT_disjoint_timer_query
    bool clipControl = false;           // EXT_clip_control (reversed-Z)
    bool msaaRenderToTexture = false;   // EXT_multisampled_render_to_texture
    bool astcLdr = false;

    static Caps query();  // needs a current context
};

// Extension entry points; null when the extension is missing. Filled by Caps::query().
struct ExtFunctions {
    PFNGLCLIPCONTROLEXTPROC clipControl = nullptr;
    PFNGLFRAMEBUFFERTEXTURE2DMULTISAMPLEEXTPROC framebufferTexture2DMultisample = nullptr;
    PFNGLRENDERBUFFERSTORAGEMULTISAMPLEEXTPROC renderbufferStorageMultisample = nullptr;
};
const ExtFunctions& ext();

bool isColorRenderable(GLenum internalFormat, const Caps& caps);
bool isFilterable(GLenum internalFormat, const Caps& caps);

}  // namespace trike::gl
