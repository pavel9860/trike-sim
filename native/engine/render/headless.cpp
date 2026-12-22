#include "render/headless.h"

#ifndef __ANDROID__
#ifndef EGL_NO_X11
#define EGL_NO_X11 1
#endif
#endif
#include <EGL/egl.h>
#include <EGL/eglext.h>

#include <cstdio>
#include <cstring>

#include "render/image/png.h"

namespace trike::render {
namespace {
// eglTerminate releases every context of a display, so it runs only when the last context goes.
int g_contexts = 0;

bool hasExt(const char* list, const char* name) { return list && std::strstr(list, name); }

std::string eglFail(const char* what) {
    char buf[128];
    std::snprintf(buf, sizeof buf, "%s failed: EGL error 0x%04x", what, static_cast<unsigned>(eglGetError()));
    return buf;
}

EGLDisplay openDisplay() {
#ifndef __ANDROID__
    const char* client = eglQueryString(EGL_NO_DISPLAY, EGL_EXTENSIONS);
    if (hasExt(client, "EGL_MESA_platform_surfaceless")) {
        auto get = reinterpret_cast<PFNEGLGETPLATFORMDISPLAYEXTPROC>(eglGetProcAddress("eglGetPlatformDisplayEXT"));
        if (get) {
            EGLDisplay d = get(EGL_PLATFORM_SURFACELESS_MESA, EGL_DEFAULT_DISPLAY, nullptr);
            if (d != EGL_NO_DISPLAY && eglInitialize(d, nullptr, nullptr)) return d;
        }
    }
#endif
    EGLDisplay d = eglGetDisplay(EGL_DEFAULT_DISPLAY);
    if (d != EGL_NO_DISPLAY && eglInitialize(d, nullptr, nullptr)) return d;
    return EGL_NO_DISPLAY;
}
}  // namespace

bool HeadlessContext::create(std::string* err) {
    destroy();
    auto fail = [this, err](const char* what) {
        if (err) *err = eglFail(what);
        destroy();
        return false;
    };
    EGLDisplay d = openDisplay();
    if (d == EGL_NO_DISPLAY) return fail("eglInitialize");
    display_ = d;
    const bool surfaceless = hasExt(eglQueryString(d, EGL_EXTENSIONS), "EGL_KHR_surfaceless_context");
    eglBindAPI(EGL_OPENGL_ES_API);
    const EGLint attribs[] = {EGL_RENDERABLE_TYPE, EGL_OPENGL_ES3_BIT, EGL_SURFACE_TYPE,
                              surfaceless ? 0 : EGL_PBUFFER_BIT, EGL_RED_SIZE, 8, EGL_GREEN_SIZE, 8,
                              EGL_BLUE_SIZE, 8, EGL_NONE};
    EGLConfig config = nullptr;
    EGLint n = 0;
    if (!eglChooseConfig(d, attribs, &config, 1, &n) || n < 1) return fail("eglChooseConfig(ES3, RGB888)");
    const EGLint ctxAttribs[] = {EGL_CONTEXT_CLIENT_VERSION, 3, EGL_NONE};
    EGLContext c = eglCreateContext(d, config, EGL_NO_CONTEXT, ctxAttribs);
    if (c == EGL_NO_CONTEXT) return fail("eglCreateContext(ES 3.0)");
    context_ = c;
    ++g_contexts;
    if (!surfaceless) {
        const EGLint pb[] = {EGL_WIDTH, 1, EGL_HEIGHT, 1, EGL_NONE};
        EGLSurface s = eglCreatePbufferSurface(d, config, pb);
        if (s == EGL_NO_SURFACE) return fail("eglCreatePbufferSurface");
        surface_ = s;
    }
    if (!makeCurrent()) return fail("eglMakeCurrent");
    gl::notifyContextLost();  // names from earlier contexts are invalid here
    return true;
}

bool HeadlessContext::makeCurrent() {
    if (!context_) return false;
    EGLSurface s = surface_ ? surface_ : EGL_NO_SURFACE;
    return eglMakeCurrent(display_, s, s, context_) == EGL_TRUE;
}

void HeadlessContext::destroy() {
    if (context_) {
        gl::notifyContextLost();
        eglMakeCurrent(display_, EGL_NO_SURFACE, EGL_NO_SURFACE, EGL_NO_CONTEXT);
        if (surface_) eglDestroySurface(display_, surface_);
        eglDestroyContext(display_, context_);
        if (--g_contexts == 0) eglTerminate(display_);
    }
    display_ = context_ = surface_ = nullptr;
}

bool OffscreenTarget::create(int w, int h, GLenum colorFormat, GLenum depthFormat) {
    if (!color_.create2D(colorFormat, w, h, 1)) return false;
    fbo_.create();
    fbo_.attachColor(color_);
    depth_.reset();
    if (depthFormat != 0) {
        if (!depth_.create(depthFormat, w, h)) return false;
        fbo_.attachDepth(depth_);
    }
    return fbo_.complete();
}

void OffscreenTarget::bind() const {
    fbo_.bind();
    glViewport(0, 0, width(), height());
}

void OffscreenTarget::read(std::vector<uint8_t>& rgba) const {
    rgba.resize(static_cast<size_t>(width()) * static_cast<size_t>(height()) * 4u);
    fbo_.bind();
    glPixelStorei(GL_PACK_ALIGNMENT, 1);
    glReadPixels(0, 0, width(), height(), GL_RGBA, GL_UNSIGNED_BYTE, rgba.data());
}

bool OffscreenTarget::savePng(const std::string& path) const {
    std::vector<uint8_t> px;
    read(px);
    return writePng(path, px.data(), width(), height(), 4, true);
}

}  // namespace trike::render
