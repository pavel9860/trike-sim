#include "render/gl/caps.h"

#ifndef __ANDROID__
#ifndef EGL_NO_X11
#define EGL_NO_X11 1
#endif
#endif
#include <EGL/egl.h>

#include <atomic>
#include <cstdio>
#include <cstring>

namespace trike::gl {
namespace {
std::atomic<uint32_t> g_generation{1};
bool g_errorChecks = false;
ExtFunctions g_ext;

template <class F>
F proc(const char* name) {
    return reinterpret_cast<F>(eglGetProcAddress(name));
}
int geti(GLenum e) {
    GLint v = 0;
    glGetIntegerv(e, &v);
    return v;
}
std::string str(GLenum e) {
    const GLubyte* s = glGetString(e);
    return s ? reinterpret_cast<const char*>(s) : "";
}
}  // namespace

uint32_t contextGeneration() { return g_generation.load(std::memory_order_relaxed); }
void notifyContextLost() {
    g_generation.fetch_add(1, std::memory_order_relaxed);
    g_ext = ExtFunctions{};
}
void setErrorChecks(bool on) { g_errorChecks = on; }
bool errorChecks() { return g_errorChecks; }

bool check(const char* where) {
    if (!g_errorChecks) return true;
    bool ok = true;
    for (int i = 0; i < 16; ++i) {
        const GLenum e = glGetError();
        if (e == GL_NO_ERROR) break;
        std::fprintf(stderr, "[render] GL error 0x%04x after %s\n", e, where);
        ok = false;
    }
    return ok;
}

const ExtFunctions& ext() { return g_ext; }

Caps Caps::query() {
    Caps c;
    c.version = str(GL_VERSION);
    c.renderer = str(GL_RENDERER);
    c.major = geti(GL_MAJOR_VERSION);
    c.minor = geti(GL_MINOR_VERSION);
    c.maxTextureSize = geti(GL_MAX_TEXTURE_SIZE);
    c.max3DTextureSize = geti(GL_MAX_3D_TEXTURE_SIZE);
    c.maxArrayLayers = geti(GL_MAX_ARRAY_TEXTURE_LAYERS);
    c.maxUniformBlockSize = geti(GL_MAX_UNIFORM_BLOCK_SIZE);
    c.maxTextureUnits = geti(GL_MAX_COMBINED_TEXTURE_IMAGE_UNITS);
    c.maxSamples = geti(GL_MAX_SAMPLES);

    const int n = geti(GL_NUM_EXTENSIONS);
    for (int i = 0; i < n; ++i) {
        const char* e = reinterpret_cast<const char*>(glGetStringi(GL_EXTENSIONS, static_cast<GLuint>(i)));
        if (!e) continue;
        auto is = [e](const char* s) { return std::strcmp(e, s) == 0; };
        if (is("GL_EXT_color_buffer_half_float")) c.colorBufferHalfFloat = true;
        else if (is("GL_EXT_color_buffer_float")) c.colorBufferFloat = true;
        else if (is("GL_OES_texture_float_linear")) c.textureFloatLinear = true;
        else if (is("GL_EXT_disjoint_timer_query")) c.timerQuery = true;
        else if (is("GL_EXT_clip_control")) c.clipControl = true;
        else if (is("GL_EXT_multisampled_render_to_texture")) c.msaaRenderToTexture = true;
        else if (is("GL_KHR_texture_compression_astc_ldr")) c.astcLdr = true;
        else if (is("GL_EXT_texture_filter_anisotropic")) glGetFloatv(GL_MAX_TEXTURE_MAX_ANISOTROPY_EXT, &c.maxAnisotropy);
    }
    c.colorBufferHalfFloat = c.colorBufferHalfFloat || c.colorBufferFloat;

    g_ext = ExtFunctions{};
    if (c.clipControl) g_ext.clipControl = proc<PFNGLCLIPCONTROLEXTPROC>("glClipControlEXT");
    if (c.msaaRenderToTexture) {
        g_ext.framebufferTexture2DMultisample =
            proc<PFNGLFRAMEBUFFERTEXTURE2DMULTISAMPLEEXTPROC>("glFramebufferTexture2DMultisampleEXT");
        g_ext.renderbufferStorageMultisample =
            proc<PFNGLRENDERBUFFERSTORAGEMULTISAMPLEEXTPROC>("glRenderbufferStorageMultisampleEXT");
    }
    c.clipControl = g_ext.clipControl != nullptr;
    c.msaaRenderToTexture = g_ext.framebufferTexture2DMultisample && g_ext.renderbufferStorageMultisample;
    return c;
}

bool isColorRenderable(GLenum f, const Caps& c) {
    switch (f) {
        case GL_R8: case GL_RG8: case GL_RGB8: case GL_RGBA8: case GL_SRGB8_ALPHA8: case GL_RGB565: case GL_RGBA4:
        case GL_RGB5_A1: case GL_RGB10_A2: return true;
        case GL_R16F: case GL_RG16F: case GL_RGBA16F: return c.colorBufferHalfFloat || c.colorBufferFloat;
        case GL_R11F_G11F_B10F: case GL_R32F: case GL_RG32F: case GL_RGBA32F: return c.colorBufferFloat;
        default: return false;
    }
}

bool isFilterable(GLenum f, const Caps& c) {
    switch (f) {
        case GL_R8: case GL_RG8: case GL_RGB8: case GL_RGBA8: case GL_SRGB8_ALPHA8: case GL_RGB565: case GL_RGBA4:
        case GL_RGB5_A1: case GL_RGB10_A2: case GL_R16F: case GL_RG16F: case GL_RGB16F: case GL_RGBA16F:
        case GL_R11F_G11F_B10F: case GL_RGB9_E5: return true;
        case GL_R32F: case GL_RG32F: case GL_RGB32F: case GL_RGBA32F: return c.textureFloatLinear;
        default: return false;
    }
}

}  // namespace trike::gl
