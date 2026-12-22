// RAII wrappers for GL objects and the render-state cache. Names are deleted only in the context generation that
// created them (see gl.h), so everything may be destroyed or re-created after context loss.
#pragma once
#include <cstddef>
#include <string>
#include <utility>
#include <vector>

#include "render/gl/gl.h"

namespace trike::gl {

class Name {
public:
    using Deleter = void (*)(GLuint);
    Name() = default;
    Name(const Name&) = delete;
    Name& operator=(const Name&) = delete;
    Name(Name&& o) noexcept : id_(o.id_), gen_(o.gen_), del_(o.del_) { o.id_ = 0; }
    Name& operator=(Name&& o) noexcept {
        if (this != &o) {
            reset();
            id_ = o.id_;
            gen_ = o.gen_;
            del_ = o.del_;
            o.id_ = 0;
        }
        return *this;
    }
    ~Name() { reset(); }
    void set(GLuint id, Deleter del) {
        reset();
        id_ = id;
        del_ = del;
        gen_ = contextGeneration();
    }
    void reset() {
        if (id_ && gen_ == contextGeneration()) del_(id_);
        id_ = 0;
    }
    GLuint get() const { return gen_ == contextGeneration() ? id_ : 0; }

private:
    GLuint id_ = 0;
    uint32_t gen_ = 0;
    Deleter del_ = nullptr;
};

class Buffer {
public:
    void create(GLenum target, size_t size, const void* data, GLenum usage = GL_STATIC_DRAW);
    // orphan: re-specify the storage first so an in-flight draw keeps the old one (no stall). Only the given range
    // is defined afterwards. Does not disturb the bound VAO.
    void update(size_t offset, size_t size, const void* data, bool orphan = false);
    void reset() { name_.reset(); }
    GLuint id() const { return name_.get(); }
    GLenum target() const { return target_; }
    size_t size() const { return size_; }

private:
    Name name_;
    GLenum target_ = GL_ARRAY_BUFFER, usage_ = GL_STATIC_DRAW;
    size_t size_ = 0;
};

class VertexArray {
public:
    void create();  // leaves the new VAO bound
    // Float (or normalised integer) attribute; binds this VAO.
    void attrib(GLuint index, const Buffer& vbo, GLint components, GLenum type, bool normalized, GLsizei stride,
                size_t offset, GLuint divisor = 0);
    // Integer attribute (uint/int in the shader).
    void attribI(GLuint index, const Buffer& vbo, GLint components, GLenum type, GLsizei stride, size_t offset,
                 GLuint divisor = 0);
    void indices(const Buffer& ibo);
    void reset() { name_.reset(); }
    GLuint id() const { return name_.get(); }

private:
    Name name_;
};

class Texture {
public:
    // levels == 0: full mip chain. Default sampling: clamp to edge, linear where the format allows it in ES 3.0.
    bool create2D(GLenum internalFormat, int w, int h, int levels = 1);
    bool create3D(GLenum internalFormat, int w, int h, int d, int levels = 1);
    bool create2DArray(GLenum internalFormat, int w, int h, int layers, int levels = 0);
    void upload2D(int level, int x, int y, int w, int h, GLenum format, GLenum type, const void* data);
    void upload3D(int level, int x, int y, int z, int w, int h, int d, GLenum format, GLenum type, const void* data);
    void setFilter(GLenum minFilter, GLenum magFilter);
    void setWrap(GLenum s, GLenum t, GLenum r = GL_CLAMP_TO_EDGE);
    void setCompare(GLenum func);  // depth textures: hardware PCF
    void setAnisotropy(float a);
    void generateMips();
    void reset() { name_.reset(); }
    GLuint id() const { return name_.get(); }
    GLenum target() const { return target_; }
    GLenum format() const { return format_; }
    int width() const { return w_; }
    int height() const { return h_; }
    int depth() const { return d_; }
    int levels() const { return levels_; }

private:
    bool create(GLenum target, GLenum fmt, int w, int h, int d, int levels);
    Name name_;
    GLenum target_ = GL_TEXTURE_2D, format_ = 0;
    int w_ = 0, h_ = 0, d_ = 1, levels_ = 1;
};

class Renderbuffer {
public:
    // samples > 1 uses EXT_multisampled_render_to_texture storage (tile-local, resolved implicitly).
    bool create(GLenum internalFormat, int w, int h, int samples = 1);
    void reset() { name_.reset(); }
    GLuint id() const { return name_.get(); }

private:
    Name name_;
};

class Framebuffer {
public:
    void create();
    void bind() const;
    // All attach functions bind the framebuffer. level/layer select a mip or a 3D / array slice.
    void attachColor(const Texture& t, int index = 0, int level = 0, int layer = 0);
    void attachColorMultisample(const Texture& t, int samples);  // implicit-resolve MSAA
    void attachDepth(const Texture& t, int layer = 0);
    void attachDepth(const Renderbuffer& rb);
    void drawBuffers(int count);
    bool complete() const;
    // Tells a tiler that the contents need not be stored (or loaded).
    void invalidate(const GLenum* attachments, int count) const;
    void reset() { name_.reset(); }
    GLuint id() const { return name_.get(); }

private:
    Name name_;
};

class Program {
public:
    // Sources are concatenated per stage. On failure `log` receives the stage, the driver log and numbered source.
    bool build(const char* const* vs, int nvs, const char* const* fs, int nfs, std::string* log, const char* name);
    // Cached uniform location (-1 if absent). Allocates only on the first query of a name.
    GLint loc(const char* uniform) const;
    // One-time setup (restore the previous program binding, so safe at any time).
    void sampler(const char* uniform, int unit);
    void bindBlock(const char* block, GLuint binding);
    void reset() {
        name_.reset();
        cache_.clear();
    }
    GLuint id() const { return name_.get(); }

private:
    Name name_;
    mutable std::vector<std::pair<std::string, GLint>> cache_;
};

enum class Blend { Off, Alpha, Premultiplied, Additive };
enum class Cull { Off, Back, Front };
enum class DepthFunc { LEqual, GEqual, Less, Greater, Equal, Always };

// Skips redundant GL state calls. Call invalidate() after code that changes GL state behind its back.
class StateCache {
public:
    static constexpr int kUnits = 16;
    void invalidate();
    void depth(bool test, bool write, DepthFunc func);
    void blend(Blend mode);
    void cull(Cull mode);
    void viewport(int x, int y, int w, int h);
    void colorMask(bool on);
    void useProgram(GLuint program);
    void bindVertexArray(GLuint vao);
    void bindTexture(int unit, GLenum target, GLuint texture);
    int stateChanges() const { return changes_; }

private:
    int test_ = -1, write_ = -1, func_ = -1, blend_ = -1, cull_ = -1, mask_ = -1;
    int vp_[4] = {-1, -1, -1, -1};
    GLuint program_ = ~0u, vao_ = ~0u;
    int activeUnit_ = -1;
    GLenum texTarget_[kUnits] = {};
    GLuint tex_[kUnits] = {};
    int changes_ = 0;
};

}  // namespace trike::gl
