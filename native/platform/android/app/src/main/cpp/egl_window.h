// EGL display, ES 3 context and window surface. The context survives the loss of the surface.
#pragma once
#include <EGL/egl.h>

struct ANativeWindow;

namespace trike::plat {

enum class SwapResult { Ok, SurfaceLost, ContextLost };

class EglWindow {
public:
    ~EglWindow() { destroy(); }
    // Creates the context when there is none, then the surface, and makes them current.
    bool attach(ANativeWindow* w, bool* newContext);
    void detach();   // surface only
    void destroy();  // everything
    bool ready() const { return surface_ != EGL_NO_SURFACE; }
    bool hasContext() const { return context_ != EGL_NO_CONTEXT; }
    SwapResult swap();
    void querySize(int* w, int* h) const;
    // Asks the display for this frame rate; the swap interval covers displays that cannot follow (90 Hz panel).
    void setFrameRate(int fps, double displayHz);

private:
    bool createContext();
    EGLDisplay display_{EGL_NO_DISPLAY};
    EGLConfig config_{nullptr};
    EGLContext context_{EGL_NO_CONTEXT};
    EGLSurface surface_{EGL_NO_SURFACE};
    ANativeWindow* window_{nullptr};
};

}  // namespace trike::plat
