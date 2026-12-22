#include "render/gl/objects.h"

#include <algorithm>
#include <cstdio>
#include <cstring>

#include "render/gl/caps.h"

namespace trike::gl {
namespace {
void delBuffer(GLuint id) { glDeleteBuffers(1, &id); }
void delVao(GLuint id) { glDeleteVertexArrays(1, &id); }
void delTexture(GLuint id) { glDeleteTextures(1, &id); }
void delRenderbuffer(GLuint id) { glDeleteRenderbuffers(1, &id); }
void delFramebuffer(GLuint id) { glDeleteFramebuffers(1, &id); }
// A deleted program that is still current cannot be selected again, which would break save/restore of the binding.
void delProgram(GLuint id) {
    GLint current = 0;
    glGetIntegerv(GL_CURRENT_PROGRAM, &current);
    if (static_cast<GLuint>(current) == id) glUseProgram(0);
    glDeleteProgram(id);
}

std::string numbered(const std::string& src) {
    std::string out;
    int line = 1;
    size_t pos = 0;
    while (pos < src.size()) {
        const size_t end = src.find('\n', pos);
        const size_t len = (end == std::string::npos ? src.size() : end) - pos;
        char num[16];
        std::snprintf(num, sizeof num, "%4d: ", line++);
        out += num;
        out.append(src, pos, len);
        out += '\n';
        pos += len + 1;
    }
    return out;
}

GLuint compile(GLenum stage, const char* const* parts, int n, std::string* log, const char* name) {
    const GLuint s = glCreateShader(stage);
    glShaderSource(s, n, parts, nullptr);
    glCompileShader(s);
    GLint ok = 0;
    glGetShaderiv(s, GL_COMPILE_STATUS, &ok);
    if (ok) return s;
    if (log) {
        char info[4096] = {};
        glGetShaderInfoLog(s, sizeof info, nullptr, info);
        std::string src;
        for (int i = 0; i < n; ++i) src += parts[i];
        *log += std::string(name) + ": " + (stage == GL_VERTEX_SHADER ? "vertex shader: " : "fragment shader: ") +
                info + "\n" + numbered(src);
    }
    glDeleteShader(s);
    return 0;
}
}  // namespace

// ---- Buffer ----
void Buffer::create(GLenum target, size_t size, const void* data, GLenum usage) {
    GLuint id = 0;
    glGenBuffers(1, &id);
    name_.set(id, delBuffer);
    target_ = target;
    usage_ = usage;
    size_ = size;
    // COPY_WRITE is not part of any VAO, so creating an index buffer cannot corrupt the bound one.
    glBindBuffer(GL_COPY_WRITE_BUFFER, id);
    glBufferData(GL_COPY_WRITE_BUFFER, static_cast<GLsizeiptr>(size), data, usage);
    glBindBuffer(GL_COPY_WRITE_BUFFER, 0);
}

void Buffer::update(size_t offset, size_t size, const void* data, bool orphan) {
    glBindBuffer(GL_COPY_WRITE_BUFFER, id());
    if (orphan) glBufferData(GL_COPY_WRITE_BUFFER, static_cast<GLsizeiptr>(size_), nullptr, usage_);
    glBufferSubData(GL_COPY_WRITE_BUFFER, static_cast<GLintptr>(offset), static_cast<GLsizeiptr>(size), data);
    glBindBuffer(GL_COPY_WRITE_BUFFER, 0);
}

// ---- VertexArray ----
void VertexArray::create() {
    GLuint id = 0;
    glGenVertexArrays(1, &id);
    name_.set(id, delVao);
    glBindVertexArray(id);
}

void VertexArray::attrib(GLuint index, const Buffer& vbo, GLint components, GLenum type, bool normalized,
                         GLsizei stride, size_t offset, GLuint divisor) {
    glBindVertexArray(id());
    glBindBuffer(GL_ARRAY_BUFFER, vbo.id());
    glEnableVertexAttribArray(index);
    glVertexAttribPointer(index, components, type, normalized ? GL_TRUE : GL_FALSE, stride,
                          reinterpret_cast<const void*>(offset));
    glVertexAttribDivisor(index, divisor);
}

void VertexArray::attribI(GLuint index, const Buffer& vbo, GLint components, GLenum type, GLsizei stride,
                          size_t offset, GLuint divisor) {
    glBindVertexArray(id());
    glBindBuffer(GL_ARRAY_BUFFER, vbo.id());
    glEnableVertexAttribArray(index);
    glVertexAttribIPointer(index, components, type, stride, reinterpret_cast<const void*>(offset));
    glVertexAttribDivisor(index, divisor);
}

void VertexArray::indices(const Buffer& ibo) {
    glBindVertexArray(id());
    glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, ibo.id());
}

// ---- Texture ----
bool Texture::create(GLenum target, GLenum fmt, int w, int h, int d, int levels) {
    if (w <= 0 || h <= 0 || d <= 0) return false;
    if (levels <= 0) {
        levels = 1;
        for (int m = std::max(w, std::max(h, target == GL_TEXTURE_3D ? d : 1)); m > 1; m >>= 1) ++levels;
    }
    GLuint id = 0;
    glGenTextures(1, &id);
    name_.set(id, delTexture);
    target_ = target;
    format_ = fmt;
    w_ = w;
    h_ = h;
    d_ = d;
    levels_ = levels;
    glBindTexture(target, id);
    while (glGetError() != GL_NO_ERROR) {}
    if (target == GL_TEXTURE_2D)
        glTexStorage2D(target, levels, fmt, w, h);
    else
        glTexStorage3D(target, levels, fmt, w, h, d);
    const bool ok = glGetError() == GL_NO_ERROR;
    const bool depth = fmt == GL_DEPTH_COMPONENT16 || fmt == GL_DEPTH_COMPONENT24 || fmt == GL_DEPTH_COMPONENT32F;
    const bool nearest = depth || fmt == GL_R32F || fmt == GL_RG32F || fmt == GL_RGBA32F || fmt == GL_R8UI ||
                         fmt == GL_R16UI || fmt == GL_R32UI || fmt == GL_RG8UI || fmt == GL_RGBA8UI ||
                         fmt == GL_RG16UI || fmt == GL_RGBA16UI || fmt == GL_R8I || fmt == GL_R16I;
    const GLint mag = nearest ? GL_NEAREST : GL_LINEAR;
    const GLint min = levels > 1 ? (nearest ? GL_NEAREST_MIPMAP_NEAREST : GL_LINEAR_MIPMAP_LINEAR) : mag;
    glTexParameteri(target, GL_TEXTURE_MIN_FILTER, min);
    glTexParameteri(target, GL_TEXTURE_MAG_FILTER, mag);
    glTexParameteri(target, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(target, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    glTexParameteri(target, GL_TEXTURE_WRAP_R, GL_CLAMP_TO_EDGE);
    if (!ok) name_.reset();
    return ok;
}

bool Texture::create2D(GLenum f, int w, int h, int levels) { return create(GL_TEXTURE_2D, f, w, h, 1, levels); }
bool Texture::create3D(GLenum f, int w, int h, int d, int levels) { return create(GL_TEXTURE_3D, f, w, h, d, levels); }
bool Texture::create2DArray(GLenum f, int w, int h, int layers, int levels) {
    return create(GL_TEXTURE_2D_ARRAY, f, w, h, layers, levels);
}

void Texture::upload2D(int level, int x, int y, int w, int h, GLenum format, GLenum type, const void* data) {
    glBindTexture(target_, id());
    glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
    glTexSubImage2D(target_, level, x, y, w, h, format, type, data);
}
void Texture::upload3D(int level, int x, int y, int z, int w, int h, int d, GLenum format, GLenum type,
                       const void* data) {
    glBindTexture(target_, id());
    glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
    glTexSubImage3D(target_, level, x, y, z, w, h, d, format, type, data);
}
void Texture::setFilter(GLenum minFilter, GLenum magFilter) {
    glBindTexture(target_, id());
    glTexParameteri(target_, GL_TEXTURE_MIN_FILTER, static_cast<GLint>(minFilter));
    glTexParameteri(target_, GL_TEXTURE_MAG_FILTER, static_cast<GLint>(magFilter));
}
void Texture::setWrap(GLenum s, GLenum t, GLenum r) {
    glBindTexture(target_, id());
    glTexParameteri(target_, GL_TEXTURE_WRAP_S, static_cast<GLint>(s));
    glTexParameteri(target_, GL_TEXTURE_WRAP_T, static_cast<GLint>(t));
    glTexParameteri(target_, GL_TEXTURE_WRAP_R, static_cast<GLint>(r));
}
void Texture::setCompare(GLenum func) {
    glBindTexture(target_, id());
    glTexParameteri(target_, GL_TEXTURE_COMPARE_MODE, GL_COMPARE_REF_TO_TEXTURE);
    glTexParameteri(target_, GL_TEXTURE_COMPARE_FUNC, static_cast<GLint>(func));
    setFilter(GL_LINEAR, GL_LINEAR);
}
void Texture::setAnisotropy(float a) {
    glBindTexture(target_, id());
    glTexParameterf(target_, GL_TEXTURE_MAX_ANISOTROPY_EXT, a);
}
void Texture::generateMips() {
    glBindTexture(target_, id());
    glGenerateMipmap(target_);
}

// ---- Renderbuffer ----
bool Renderbuffer::create(GLenum fmt, int w, int h, int samples) {
    GLuint id = 0;
    glGenRenderbuffers(1, &id);
    name_.set(id, delRenderbuffer);
    glBindRenderbuffer(GL_RENDERBUFFER, id);
    while (glGetError() != GL_NO_ERROR) {}
    if (samples > 1 && ext().renderbufferStorageMultisample)
        ext().renderbufferStorageMultisample(GL_RENDERBUFFER, samples, fmt, w, h);
    else
        glRenderbufferStorage(GL_RENDERBUFFER, fmt, w, h);
    const bool ok = glGetError() == GL_NO_ERROR;
    glBindRenderbuffer(GL_RENDERBUFFER, 0);
    return ok;
}

// ---- Framebuffer ----
void Framebuffer::create() {
    GLuint id = 0;
    glGenFramebuffers(1, &id);
    name_.set(id, delFramebuffer);
}
void Framebuffer::bind() const { glBindFramebuffer(GL_FRAMEBUFFER, id()); }

void Framebuffer::attachColor(const Texture& t, int index, int level, int layer) {
    bind();
    const GLenum a = GL_COLOR_ATTACHMENT0 + static_cast<GLenum>(index);
    if (t.target() == GL_TEXTURE_2D)
        glFramebufferTexture2D(GL_FRAMEBUFFER, a, GL_TEXTURE_2D, t.id(), level);
    else
        glFramebufferTextureLayer(GL_FRAMEBUFFER, a, t.id(), level, layer);
}
void Framebuffer::attachColorMultisample(const Texture& t, int samples) {
    bind();
    if (samples > 1 && ext().framebufferTexture2DMultisample)
        ext().framebufferTexture2DMultisample(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, t.id(), 0, samples);
    else
        glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, t.id(), 0);
}
void Framebuffer::attachDepth(const Texture& t, int layer) {
    bind();
    if (t.target() == GL_TEXTURE_2D)
        glFramebufferTexture2D(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_TEXTURE_2D, t.id(), 0);
    else
        glFramebufferTextureLayer(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, t.id(), 0, layer);
}
void Framebuffer::attachDepth(const Renderbuffer& rb) {
    bind();
    glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_RENDERBUFFER, rb.id());
}
void Framebuffer::drawBuffers(int count) {
    bind();
    GLenum b[4] = {GL_COLOR_ATTACHMENT0, GL_COLOR_ATTACHMENT1, GL_COLOR_ATTACHMENT2, GL_COLOR_ATTACHMENT3};
    if (count == 0) b[0] = GL_NONE;
    glDrawBuffers(std::max(1, std::min(count, 4)), b);
    if (count == 0) glReadBuffer(GL_NONE);
}
bool Framebuffer::complete() const {
    bind();
    return glCheckFramebufferStatus(GL_FRAMEBUFFER) == GL_FRAMEBUFFER_COMPLETE;
}
void Framebuffer::invalidate(const GLenum* attachments, int count) const {
    bind();
    glInvalidateFramebuffer(GL_FRAMEBUFFER, count, attachments);
}

// ---- Program ----
bool Program::build(const char* const* vs, int nvs, const char* const* fs, int nfs, std::string* log,
                    const char* name) {
    reset();
    const GLuint v = compile(GL_VERTEX_SHADER, vs, nvs, log, name);
    if (!v) return false;
    const GLuint f = compile(GL_FRAGMENT_SHADER, fs, nfs, log, name);
    if (!f) {
        glDeleteShader(v);
        return false;
    }
    const GLuint p = glCreateProgram();
    glAttachShader(p, v);
    glAttachShader(p, f);
    glLinkProgram(p);
    glDetachShader(p, v);
    glDetachShader(p, f);
    glDeleteShader(v);
    glDeleteShader(f);
    GLint ok = 0;
    glGetProgramiv(p, GL_LINK_STATUS, &ok);
    if (!ok) {
        if (log) {
            char info[4096] = {};
            glGetProgramInfoLog(p, sizeof info, nullptr, info);
            *log += std::string(name) + ": link: " + info + "\n";
        }
        glDeleteProgram(p);
        return false;
    }
    name_.set(p, delProgram);
    return true;
}

GLint Program::loc(const char* uniform) const {
    for (const auto& e : cache_)
        if (std::strcmp(e.first.c_str(), uniform) == 0) return e.second;
    const GLint l = glGetUniformLocation(id(), uniform);
    cache_.emplace_back(uniform, l);
    return l;
}

void Program::sampler(const char* uniform, int unit) {
    const GLint l = loc(uniform);
    if (l < 0) return;
    GLint prev = 0;
    glGetIntegerv(GL_CURRENT_PROGRAM, &prev);
    glUseProgram(id());
    glUniform1i(l, unit);
    glUseProgram(static_cast<GLuint>(prev));
}

void Program::bindBlock(const char* block, GLuint binding) {
    const GLuint i = glGetUniformBlockIndex(id(), block);
    if (i != GL_INVALID_INDEX) glUniformBlockBinding(id(), i, binding);
}

// ---- StateCache ----
void StateCache::invalidate() {
    test_ = write_ = func_ = blend_ = cull_ = mask_ = -1;
    vp_[0] = vp_[1] = vp_[2] = vp_[3] = -1;
    program_ = vao_ = ~0u;
    activeUnit_ = -1;
    for (int i = 0; i < kUnits; ++i) {
        texTarget_[i] = 0;
        tex_[i] = 0;
    }
}

void StateCache::depth(bool test, bool write, DepthFunc func) {
    if (test_ != static_cast<int>(test)) {
        test ? glEnable(GL_DEPTH_TEST) : glDisable(GL_DEPTH_TEST);
        test_ = test;
        ++changes_;
    }
    if (write_ != static_cast<int>(write)) {
        glDepthMask(write ? GL_TRUE : GL_FALSE);
        write_ = write;
        ++changes_;
    }
    if (func_ != static_cast<int>(func)) {
        static const GLenum k[] = {GL_LEQUAL, GL_GEQUAL, GL_LESS, GL_GREATER, GL_EQUAL, GL_ALWAYS};
        glDepthFunc(k[static_cast<int>(func)]);
        func_ = static_cast<int>(func);
        ++changes_;
    }
}

void StateCache::blend(Blend mode) {
    if (blend_ == static_cast<int>(mode)) return;
    if (mode == Blend::Off) {
        glDisable(GL_BLEND);
    } else {
        glEnable(GL_BLEND);
        if (mode == Blend::Alpha)
            glBlendFuncSeparate(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA, GL_ONE, GL_ONE_MINUS_SRC_ALPHA);
        else if (mode == Blend::Premultiplied)
            glBlendFunc(GL_ONE, GL_ONE_MINUS_SRC_ALPHA);
        else
            glBlendFunc(GL_ONE, GL_ONE);
    }
    blend_ = static_cast<int>(mode);
    ++changes_;
}

void StateCache::cull(Cull mode) {
    if (cull_ == static_cast<int>(mode)) return;
    if (mode == Cull::Off) {
        glDisable(GL_CULL_FACE);
    } else {
        glEnable(GL_CULL_FACE);
        glCullFace(mode == Cull::Back ? GL_BACK : GL_FRONT);
    }
    cull_ = static_cast<int>(mode);
    ++changes_;
}

void StateCache::viewport(int x, int y, int w, int h) {
    if (vp_[0] == x && vp_[1] == y && vp_[2] == w && vp_[3] == h) return;
    glViewport(x, y, w, h);
    vp_[0] = x;
    vp_[1] = y;
    vp_[2] = w;
    vp_[3] = h;
    ++changes_;
}

void StateCache::colorMask(bool on) {
    if (mask_ == static_cast<int>(on)) return;
    const GLboolean b = on ? GL_TRUE : GL_FALSE;
    glColorMask(b, b, b, b);
    mask_ = on;
    ++changes_;
}

void StateCache::useProgram(GLuint p) {
    if (program_ == p) return;
    glUseProgram(p);
    program_ = p;
    ++changes_;
}

void StateCache::bindVertexArray(GLuint v) {
    if (vao_ == v) return;
    glBindVertexArray(v);
    vao_ = v;
    ++changes_;
}

void StateCache::bindTexture(int unit, GLenum target, GLuint texture) {
    const bool cached = unit < kUnits;
    if (cached && texTarget_[unit] == target && tex_[unit] == texture) return;
    if (activeUnit_ != unit) {
        glActiveTexture(GL_TEXTURE0 + static_cast<GLenum>(unit));
        activeUnit_ = unit;
    }
    glBindTexture(target, texture);
    if (cached) {
        texTarget_[unit] = target;
        tex_[unit] = texture;
    }
    ++changes_;
}

}  // namespace trike::gl
