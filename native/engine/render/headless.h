// Off-screen EGL context (surfaceless, else 1x1 pbuffer) for the host runner and tests, and an off-screen render
// target that stands in for the default framebuffer.
#pragma once
#include <cstdint>
#include <string>
#include <vector>

#include "render/gl/objects.h"

namespace trike::render {

class HeadlessContext {
public:
    HeadlessContext() = default;
    HeadlessContext(const HeadlessContext&) = delete;
    HeadlessContext& operator=(const HeadlessContext&) = delete;
    ~HeadlessContext() { destroy(); }
    bool create(std::string* err);  // GLES 3.x, made current on this thread
    void destroy();                 // bumps the GL context generation
    bool makeCurrent();
    bool valid() const { return context_ != nullptr; }
    bool surfaceless() const { return context_ != nullptr && surface_ == nullptr; }

private:
    void* display_ = nullptr;
    void* context_ = nullptr;
    void* surface_ = nullptr;
};

class OffscreenTarget {
public:
    // depthFormat 0: colour only.
    bool create(int w, int h, GLenum colorFormat = GL_RGBA8, GLenum depthFormat = GL_DEPTH_COMPONENT24);
    void bind() const;  // framebuffer and viewport
    const gl::Framebuffer& fbo() const { return fbo_; }
    const gl::Texture& color() const { return color_; }
    int width() const { return color_.width(); }
    int height() const { return color_.height(); }
    void read(std::vector<uint8_t>& rgba) const;  // RGBA8, bottom row first
    bool savePng(const std::string& path) const;

private:
    gl::Texture color_;
    gl::Renderbuffer depth_;
    gl::Framebuffer fbo_;
};

}  // namespace trike::render
