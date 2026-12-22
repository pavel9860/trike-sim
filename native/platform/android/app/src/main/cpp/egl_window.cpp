#include "egl_window.h"

#include <android/api-level.h>
#include <android/native_window.h>
#include <dlfcn.h>

#include <algorithm>
#include <cmath>

#include "log.h"

namespace trike::plat {

bool EglWindow::createContext() {
    display_ = eglGetDisplay(EGL_DEFAULT_DISPLAY);
    if (!eglInitialize(display_, nullptr, nullptr)) return false;
    // No depth or MSAA: the scene is drawn off-screen, only the present and UI passes reach the window.
    const EGLint attr[] = {EGL_RENDERABLE_TYPE, 0x0040 /* EGL_OPENGL_ES3_BIT */, EGL_SURFACE_TYPE, EGL_WINDOW_BIT,
                           EGL_RED_SIZE, 8, EGL_GREEN_SIZE, 8, EGL_BLUE_SIZE, 8, EGL_NONE};
    EGLConfig found[32];
    EGLint n = 0;
    if (!eglChooseConfig(display_, attr, found, 32, &n) || n < 1) return false;
    config_ = found[0];
    for (EGLint i = 0; i < n; ++i) {  // sorting prefers deeper formats: look for an exact RGB888 without depth
        auto get = [&](EGLint a) { EGLint v = 0; eglGetConfigAttrib(display_, found[i], a, &v); return v; };
        if (get(EGL_RED_SIZE) == 8 && get(EGL_DEPTH_SIZE) == 0 && get(EGL_SAMPLES) == 0) {
            config_ = found[i];
            break;
        }
    }
    const EGLint ctx[] = {EGL_CONTEXT_CLIENT_VERSION, 3, EGL_NONE};
    context_ = eglCreateContext(display_, config_, EGL_NO_CONTEXT, ctx);
    return context_ != EGL_NO_CONTEXT;
}

bool EglWindow::attach(ANativeWindow* w, bool* newContext) {
    *newContext = false;
    if (!hasContext()) {
        if (!createContext()) {
            LOGE("EGL context creation failed: 0x%x", eglGetError());
            destroy();
            return false;
        }
        *newContext = true;
    }
    window_ = w;
    surface_ = eglCreateWindowSurface(display_, config_, w, nullptr);
    if (surface_ != EGL_NO_SURFACE && eglMakeCurrent(display_, surface_, surface_, context_)) return true;
    LOGE("EGL surface failed: 0x%x", eglGetError());
    destroy();
    return false;
}

void EglWindow::detach() {
    if (display_ == EGL_NO_DISPLAY) return;
    eglMakeCurrent(display_, EGL_NO_SURFACE, EGL_NO_SURFACE, EGL_NO_CONTEXT);
    if (surface_ != EGL_NO_SURFACE) eglDestroySurface(display_, surface_);
    surface_ = EGL_NO_SURFACE;
    window_ = nullptr;
}

void EglWindow::destroy() {
    detach();
    if (context_ != EGL_NO_CONTEXT) eglDestroyContext(display_, context_);
    context_ = EGL_NO_CONTEXT;
    if (display_ != EGL_NO_DISPLAY) eglTerminate(display_);
    display_ = EGL_NO_DISPLAY;
}

SwapResult EglWindow::swap() {
    if (eglSwapBuffers(display_, surface_)) return SwapResult::Ok;
    return eglGetError() == EGL_CONTEXT_LOST ? SwapResult::ContextLost : SwapResult::SurfaceLost;
}

void EglWindow::querySize(int* w, int* h) const {
    EGLint ew = 0, eh = 0;
    eglQuerySurface(display_, surface_, EGL_WIDTH, &ew);
    eglQuerySurface(display_, surface_, EGL_HEIGHT, &eh);
    *w = ew;
    *h = eh;
}

void EglWindow::setFrameRate(int fps, double displayHz) {
    if (!ready()) return;
    using Fn = int32_t (*)(ANativeWindow*, float, int8_t);  // API 30
    static const Fn fn = reinterpret_cast<Fn>(dlsym(RTLD_DEFAULT, "ANativeWindow_setFrameRate"));
    if (fn) fn(window_, static_cast<float>(fps), 0 /* FRAME_RATE_COMPATIBILITY_DEFAULT */);
    // Truncation: 90 Hz with a 60 fps request keeps interval 1, so a panel that stays at 90 Hz never drops to 45.
    const int interval = std::max(1, static_cast<int>(displayHz / fps + 0.05));
    eglSwapInterval(display_, interval);
    LOGI("frame rate %d fps on a %.0f Hz display, swap interval %d", fps, displayHz, interval);
}

}  // namespace trike::plat
