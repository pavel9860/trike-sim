// Shared headless GLES context for render tests (one per process).
#pragma once
#include <cstdio>
#include <string>
#include "doctest/doctest.h"
#include "render/gl/caps.h"
#include "render/headless.h"

namespace trike::render::test {

inline HeadlessContext& context() {
    static HeadlessContext ctx;
    static bool tried = false;
    if (!tried) {
        tried = true;
        std::string err;
        if (!ctx.create(&err)) std::fprintf(stderr, "headless context failed: %s\n", err.c_str());
        gl::setErrorChecks(true);
    }
    return ctx;
}

inline const gl::Caps& caps() {
    static gl::Caps c = (context(), gl::Caps::query());
    return c;
}

inline const char* outDir() { return "/tmp/render_out"; }

}  // namespace trike::render::test
