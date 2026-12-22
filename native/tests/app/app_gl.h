// Headless GL environment for the app tests: a context that can be destroyed and re-created (context-loss test)
// plus an offscreen target that frame() draws into (the "default framebuffer" of the host runner).
#pragma once
#include <cstdio>
#include <memory>
#include <string>

#include "render/gl/gl.h"
#include "render/headless.h"

namespace apptest {

struct GlEnv {
    std::unique_ptr<trike::render::HeadlessContext> ctx;
    std::unique_ptr<trike::render::OffscreenTarget> target;

    bool create(int w, int h) {
        ctx = std::make_unique<trike::render::HeadlessContext>();
        std::string err;
        if (!ctx->create(&err)) {
            std::fprintf(stderr, "headless context failed: %s\n", err.c_str());
            return false;
        }
        trike::gl::setErrorChecks(true);
        target = std::make_unique<trike::render::OffscreenTarget>();
        if (!target->create(w, h)) return false;
        target->bind();
        return true;
    }
    // Target first, while its context is still current; then the context.
    void destroy() {
        target.reset();
        ctx.reset();
    }
    ~GlEnv() { destroy(); }
};

}  // namespace apptest
