#include "render/ui/font.h"

#include <chrono>
#include <cmath>
#include <cstddef>

namespace trike::render::ui {
namespace {

constexpr float kPif = 3.14159265f;
constexpr int kCellW = 56, kCellH = 72, kCols = 16, kRows = 6;  // ASCII 32..127, 4 texels per grid unit
constexpr float kTexPerUnit = 4.0f;

const char* const kVS = R"GLSL(
layout(location = 0) in vec4 iCH;
layout(location = 1) in vec2 iRot;
layout(location = 2) in vec4 iP;
layout(location = 3) in vec4 iE;
layout(location = 4) in vec4 iCol;
uniform mat4 uModel;
uniform float u3D;
out vec2 vL;
out vec2 vUv;
out vec3 vPos;
flat out vec4 vP;
flat out vec4 vE;
flat out vec4 vCol;
void main() {
    vec2 corners[6] = vec2[6](vec2(-1.0, -1.0), vec2(1.0, -1.0), vec2(1.0, 1.0), vec2(-1.0, -1.0), vec2(1.0, 1.0),
                              vec2(-1.0, 1.0));
    vec2 k = corners[gl_VertexID];
    vec2 l = k * iCH.zw;
    vec2 w = iCH.xy + l.x * iRot + l.y * vec2(-iRot.y, iRot.x);
    vL = l;
    vUv = mix(iE.xy, iE.zw, k * 0.5 + 0.5);
    vP = iP;
    vE = iE;
    vCol = iCol;
    vec4 m = uModel * vec4(w, 0.0, 1.0);
    vPos = m.xyz;
    gl_Position = u3D > 0.5 ? finalizeClip(uViewProj * vec4(m.xyz, 1.0)) : m;
}
)GLSL";

const char* const kFS = R"GLSL(
uniform sampler2D uFont;
uniform float uFontMax;
uniform float u3D;
uniform vec3 uNormal;
uniform float uEmissive;
in vec2 vL;
in vec2 vUv;
in vec3 vPos;
flat in vec4 vP;
flat in vec4 vE;
flat in vec4 vCol;
layout(location = 0) out vec4 oColor;
float roundRect(vec2 p, vec2 half_, float r) {
    vec2 q = abs(p) - (half_ - r);
    return length(max(q, 0.0)) + min(max(q.x, q.y), 0.0) - r;
}
float sdf() {
    int t = int(vP.x + 0.5);
    if (t == 0) return (texture(uFont, vUv).r * uFontMax - vP.y) * vP.z;
    if (t == 1) {
        float d = roundRect(vL, vE.xy, vP.y);
        return vP.z > 0.0 ? abs(d + 0.5 * vP.z) - 0.5 * vP.z : d;
    }
    if (t == 2) {
        float len = vP.y;
        float x = clamp(vL.x + 0.5 * len, 0.0, len);
        float w = mix(vP.z, vP.w, x / max(len, 1e-6));
        return length(vec2(vL.x + 0.5 * len - x, vL.y)) - w;
    }
    if (t == 3) {
        float r = length(vL);
        float phi = atan(vL.x, vL.y);
        float dphi = abs(mod(phi - vE.x + PI, 2.0 * PI) - PI);
        return max(abs(r - vP.y) - vP.z, (dphi - vE.y) * r);
    }
    if (t == 4) {
        float d = length(vL) - vP.y;
        return vP.z > 0.0 ? abs(d + 0.5 * vP.z) - 0.5 * vP.z : d;
    }
    if (t == 6) return max(roundRect(vL, vE.xy, vP.y), (vL.y * vE.w - vP.z));   // fill up to a level
    const float k = 1.7320508;
    vec2 p = vL / vP.y;
    p.x = abs(p.x) - 1.0;
    p.y = p.y + 1.0 / k;
    if (p.x + k * p.y > 0.0) p = vec2(p.x - k * p.y, -k * p.x - p.y) / 2.0;
    p.x -= clamp(p.x, -2.0, 0.0);
    return -length(p) * sign(p.y) * vP.y;
}
vec3 srgbToLinear(vec3 c) { return mix(c / 12.92, pow((c + 0.055) / 1.055, vec3(2.4)), step(vec3(0.04045), c)); }
void main() {
    float a;
    if (int(vP.x + 0.5) == 7) {
        float r = length(vL / vE.xy);
        a = vCol.a * pow(clamp(1.0 - r, 0.0, 1.0), 1.6);
    } else {
        float d = sdf();
        float aa = max(length(vec2(dFdx(d), dFdy(d))), 1e-6);
        a = clamp(0.5 - d / aa, 0.0, 1.0) * vCol.a;
    }
    if (a < 0.002) discard;
    vec3 c = vCol.rgb;
    if (u3D > 0.5) {
        vec3 n = normalize(uNormal);
        vec3 E = sunIlluminance() * max(dot(n, uSunDir.xyz), 0.0) * sceneShadow(vPos) + skyIrradiance(n);
        c = finalizeColor(srgbToLinear(c) * (E / PI + uEmissive * uSunDir.w), 1.0).rgb;
    }
    oColor = vec4(c * a, a);
}
)GLSL";

struct Glyph {
    char c;
    const char* s;
};
const Glyph kGlyphs[] = {
    {' ', ""},
    {'0', "2c6c8a826020020a2c"},
    {'1', "1a4c40 2060"},
    {'2', "0a2c6c8a870080"},
    {'3', "0a2c6c8a886636 668482602002"},
    {'4', "606c0484"},
    {'5', "8c0c07578582602002"},
    {'6', "7c3c090220608285672705"},
    {'7', "0c8c30"},
    {'8', "2c6c8a886626080a2c 2604022060828466"},
    {'9', "1050838a6c2c0a07256587"},
    {'A', "000a2c6c8a80 0484"},
    {'B', "000c6c8a886606 6684826000"},
    {'C', "8a6c2c0a02206082"},
    {'D', "000c5c89835000"},
    {'E', "8c0c0080 0666"},
    {'F', "8c0c00 0666"},
    {'G', "8a6c2c0a022060828646"},
    {'H', "000c 808c 0686"},
    {'I', "1c7c 4c40 1070"},
    {'J', "8c82602002"},
    {'K', "000c 8c05 2780"},
    {'L', "0c0080"},
    {'M', "000c468c80"},
    {'N', "000c808c"},
    {'O', "2c6c8a826020020a2c"},
    {'P', "000c6c8a88660606"},
    {'Q', "2c6c8a826020020a2c 5380"},
    {'R', "000c6c8a886606 4680"},
    {'S', "8a6c2c0a0826668482602002"},
    {'T', "0c8c 4c40"},
    {'U', "0c022060828c"},
    {'V', "0c408c"},
    {'W', "0c2047608c"},
    {'X', "008c 0c80"},
    {'Y', "0c468c 4640"},
    {'Z', "0c8c0080"},
    {'.', "4041"},
    {',', "4230"},
    {'-', "1676"},
    {'+', "1676 4349"},
    {'=', "1878 1474"},
    {'/', "108c"},
    {':', "4243 494a"},
    {'%', "108c 1b2b 7172"},
    {'^', "174c77"},
    {'<', "7b1671"},
    {'>', "1b7611"},
    {'(', "5c3a3250"},
    {')', "3c5a5230"},
    {'x', "1872 1278"},
    {'\'', "4c49"},
    {'!', "4c44 4041"},
    {'?', "0a2c6c8a884644 4041"},
    {'*', "4349 1478 1874"},
    {'_', "0080"},
};

const char* lookup(char c) {
    for (const Glyph& g : kGlyphs)
        if (g.c == c) return g.s;
    return nullptr;
}

int coord(char ch) { return ch >= 'a' ? ch - 'a' + 10 : ch - '0'; }

float segmentDist(float px, float py, float ax, float ay, float bx, float by) {
    const float dx = bx - ax, dy = by - ay, l2 = dx * dx + dy * dy;
    float t = l2 > 0.0f ? ((px - ax) * dx + (py - ay) * dy) / l2 : 0.0f;
    t = t < 0.0f ? 0.0f : (t > 1.0f ? 1.0f : t);
    return std::hypot(px - ax - t * dx, py - ay - t * dy);
}

}  // namespace

const char* Font::strokes(char c) {
    if (c >= 'a' && c <= 'z' && c != 'x') c = static_cast<char>(c - 'a' + 'A');
    return lookup(c);
}

float Font::strokeDistance(char c, float x, float y) {
    float best = 1e9f;
    const char* s = strokes(c);
    if (!s) return best;
    bool pen = false;
    float lx = 0.0f, ly = 0.0f;
    while (*s) {
        if (*s == ' ') {
            pen = false;
            ++s;
            continue;
        }
        const float px = static_cast<float>(coord(s[0])), py = static_cast<float>(coord(s[1]));
        s += 2;
        if (pen) best = std::fmin(best, segmentDist(x, y, lx, ly, px, py));
        lx = px;
        ly = py;
        pen = true;
    }
    return best;
}

bool Font::build(std::string* log) {
    const auto t0 = std::chrono::steady_clock::now();
    const int w = kCellW * kCols, h = kCellH * kRows;
    std::vector<uint8_t> img(static_cast<size_t>(w) * static_cast<size_t>(h), 255);
    std::vector<float> dist(static_cast<size_t>(kCellW) * kCellH);
    for (int ci = 0; ci < kCols * kRows; ++ci) {
        const char c = static_cast<char>(32 + ci);
        const char* s = c < 127 ? strokes(c) : nullptr;
        if (!s || !*s) continue;
        std::fill(dist.begin(), dist.end(), kMaxDist);
        bool pen = false;
        float lx = 0.0f, ly = 0.0f;
        while (*s) {
            if (*s == ' ') {
                pen = false;
                ++s;
                continue;
            }
            const float px = static_cast<float>(coord(s[0])), py = static_cast<float>(coord(s[1]));
            s += 2;
            if (pen) {  // only the texels within reach of the segment
                const float r = kMaxDist;
                auto tx = [](float gx) { return static_cast<int>((gx + kMargin) * kTexPerUnit); };
                const int x0 = std::max(0, tx(std::min(lx, px) - r)), x1 = std::min(kCellW - 1, tx(std::max(lx, px) + r));
                const int y0 = std::max(0, tx(std::min(ly, py) - r)), y1 = std::min(kCellH - 1, tx(std::max(ly, py) + r));
                for (int y = y0; y <= y1; ++y)
                    for (int x = x0; x <= x1; ++x) {
                        const float gx = (static_cast<float>(x) + 0.5f) / kTexPerUnit - kMargin;
                        const float gy = (static_cast<float>(y) + 0.5f) / kTexPerUnit - kMargin;
                        float& d = dist[static_cast<size_t>(y * kCellW + x)];
                        d = std::fmin(d, segmentDist(gx, gy, lx, ly, px, py));
                    }
            }
            lx = px;
            ly = py;
            pen = true;
        }
        const int ox = (ci % kCols) * kCellW, oy = (ci / kCols) * kCellH;
        for (int y = 0; y < kCellH; ++y)
            for (int x = 0; x < kCellW; ++x)
                img[static_cast<size_t>((oy + y) * w + ox + x)] = static_cast<uint8_t>(
                    std::lround(dist[static_cast<size_t>(y * kCellW + x)] / kMaxDist * 255.0f));
    }
    if (!tex_.create2D(GL_R8, w, h, 0)) {
        if (log) *log += "font atlas texture failed\n";
        return false;
    }
    glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
    tex_.upload2D(0, 0, 0, w, h, GL_RED, GL_UNSIGNED_BYTE, img.data());
    glPixelStorei(GL_UNPACK_ALIGNMENT, 4);
    tex_.generateMips();
    tex_.setFilter(GL_LINEAR_MIPMAP_LINEAR, GL_LINEAR);
    buildMs_ = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    return true;
}

void Font::uv(char c, float out[4]) const {
    int ci = static_cast<unsigned char>(c) - 32;
    if (ci < 0 || ci >= kCols * kRows) ci = 0;
    if (c >= 'a' && c <= 'z' && c != 'x') ci = c - 'a' + 'A' - 32;
    const float x = static_cast<float>((ci % kCols) * kCellW), y = static_cast<float>((ci / kCols) * kCellH);
    out[0] = x / static_cast<float>(kCellW * kCols);
    out[1] = y / static_cast<float>(kCellH * kRows);
    out[2] = (x + static_cast<float>(kCellW)) / static_cast<float>(kCellW * kCols);
    out[3] = (y + static_cast<float>(kCellH)) / static_cast<float>(kCellH * kRows);
}

Batch::Batch(size_t capacity) : v_(capacity) {}

Instance* Batch::push(float cx, float cy, float hw, float hh, float type) {
    if (n_ >= v_.size()) return nullptr;
    Instance& i = v_[n_++];
    i = Instance{{cx, cy, hw, hh}, {1.0f, 0.0f}, {type, 0, 0, 0}, {0, 0, 0, 0}, {}};
    return &i;
}

void Batch::rect(float cx, float cy, float hw, float hh, float radius, Color c, float stroke) {
    const float pad = std::min(hw, hh) * 0.08f + (yDown_ ? 1.0f : 0.0006f);
    if (Instance* i = push(cx, cy, hw + pad, hh + pad, 1.0f)) {
        i->p[1] = std::min(radius, std::min(hw, hh));
        i->p[2] = stroke;
        i->e[0] = hw;
        i->e[1] = hh;
        i->col = c;
    }
}

void Batch::fill(float cx, float cy, float hw, float hh, float radius, float level, Color c) {
    const float pad = std::min(hw, hh) * 0.08f + (yDown_ ? 1.0f : 0.0006f);
    if (Instance* i = push(cx, cy, hw + pad, hh + pad, 6.0f)) {
        // Visible where (y * sign - limit) < 0 with sign such that the lower part remains.
        const float sign = yDown_ ? -1.0f : 1.0f;
        i->p[1] = std::min(radius, std::min(hw, hh));
        i->p[2] = -hh + 2.0f * hh * level;
        i->e[0] = hw;
        i->e[1] = hh;
        i->e[3] = sign;
        i->col = c;
    }
}

void Batch::circle(float cx, float cy, float radius, Color c, float stroke) {
    const float h = radius * 1.08f + (yDown_ ? 1.0f : 0.0006f);
    if (Instance* i = push(cx, cy, h, h, 4.0f)) {
        i->p[1] = radius;
        i->p[2] = stroke;
        i->col = c;
    }
}

void Batch::line(float x0, float y0, float x1, float y1, float w0, float w1, Color c) {
    const float dx = x1 - x0, dy = y1 - y0, len = std::hypot(dx, dy);
    const float w = std::max(w0, w1), pad = yDown_ ? 1.0f : 0.0006f;
    if (Instance* i = push(0.5f * (x0 + x1), 0.5f * (y0 + y1), 0.5f * len + w + pad, w + pad, 2.0f)) {
        if (len > 0.0f) {
            i->rot[0] = dx / len;
            i->rot[1] = dy / len;
        }
        i->p[1] = len;
        i->p[2] = w0;
        i->p[3] = w1;
        i->col = c;
    }
}

void Batch::arc(float cx, float cy, float radius, float halfWidth, float a0, float a1, Color c) {
    const float h = radius + halfWidth + (yDown_ ? 1.0f : 0.0006f);
    if (Instance* i = push(cx, cy, h, h, 3.0f)) {
        i->p[1] = radius;
        i->p[2] = halfWidth;
        const float mid = 0.5f * (a0 + a1);
        i->e[0] = yDown_ ? kPif - mid : mid;
        i->e[1] = 0.5f * std::fabs(a1 - a0);
        i->col = c;
    }
}

void Batch::triangle(float cx, float cy, float radius, float angle, Color c) {
    const float h = radius * 2.2f;
    if (Instance* i = push(cx, cy, h, h, 5.0f)) {
        // Local +y is the apex; on a y-down screen the apex has to be turned upwards.
        const float a = yDown_ ? angle + kPif : -angle;
        i->rot[0] = std::cos(a);
        i->rot[1] = std::sin(a);
        i->p[1] = radius;
        i->col = c;
    }
}

void Batch::glow(float cx, float cy, float hw, float hh, float angle, Color c) {
    if (Instance* i = push(cx, cy, hw, hh, 7.0f)) {
        i->rot[0] = std::cos(angle);
        i->rot[1] = std::sin(angle);
        i->e[0] = hw;
        i->e[1] = hh;
        i->col = c;
    }
}

float Batch::textWidth(float size, const char* str) {
    size_t n = 0;
    while (str[n]) ++n;
    return n == 0 ? 0.0f : size / 12.0f * (static_cast<float>(n) * 10.0f - 2.0f);
}

float Batch::text(const Font& font, float x, float y, float size, const char* str, Color c, Align align,
                  float weight) {
    const float width = textWidth(size, str);
    if (align == Align::Centre) x -= 0.5f * width;
    if (align == Align::Right) x -= width;
    const float unit = size / 12.0f;  // grid unit in batch units
    // Glyphs are drawn a little narrower than their 8-unit box so that bold strokes do not touch.
    const float hw = (4.0f + Font::kMargin) * 0.86f * unit, hh = (6.0f + Font::kMargin) * unit;
    float cx = x + 4.0f * unit;
    for (const char* p = str; *p; ++p, cx += 10.0f * unit) {
        if (*p == ' ') continue;
        if (Instance* i = push(cx, y, hw, hh, 0.0f)) {
            float uv[4];
            font.uv(*p, uv);
            i->p[1] = weight * 12.0f;  // grid units
            i->p[2] = unit;
            i->e[0] = uv[0];
            i->e[1] = yDown_ ? uv[3] : uv[1];
            i->e[2] = uv[2];
            i->e[3] = yDown_ ? uv[1] : uv[3];
            i->col = c;
        }
    }
    return width;
}

bool BatchRenderer::init(const char* name, const std::string& sceneShadowGlsl, size_t capacity, std::string* log) {
    const std::string fs = sceneShadowGlsl + kFS;
    if (!shaderlib::buildProgram(prog_, name, kVS, fs.c_str(), "", log)) return false;
    prog_.sampler("uFont", kUnitFont);
    for (int k = 0; k < kRing; ++k) {
        vbo_[k].create(GL_ARRAY_BUFFER, capacity * sizeof(Instance), nullptr, GL_STREAM_DRAW);
        vao_[k].create();
        const GLsizei s = sizeof(Instance);
        vao_[k].attrib(0, vbo_[k], 4, GL_FLOAT, false, s, offsetof(Instance, ch), 1);
        vao_[k].attrib(1, vbo_[k], 2, GL_FLOAT, false, s, offsetof(Instance, rot), 1);
        vao_[k].attrib(2, vbo_[k], 4, GL_FLOAT, false, s, offsetof(Instance, p), 1);
        vao_[k].attrib(3, vbo_[k], 4, GL_FLOAT, false, s, offsetof(Instance, e), 1);
        vao_[k].attrib(4, vbo_[k], 4, GL_UNSIGNED_BYTE, true, s, offsetof(Instance, col), 1);
        glBindVertexArray(0);
    }
    return true;
}

void BatchRenderer::reset() {
    prog_.reset();
    for (int k = 0; k < kRing; ++k) {
        vbo_[k].reset();
        vao_[k].reset();
    }
}

void BatchRenderer::upload(const Batch& b) {
    ring_ = (ring_ + 1) % kRing;
    if (b.size() > 0) vbo_[ring_].update(0, b.size() * sizeof(Instance), b.data(), true);
}

void BatchRenderer::setNormal(float x, float y, float z, float emissive) {
    glUniform3f(prog_.loc("uNormal"), x, y, z);
    glUniform1f(prog_.loc("uEmissive"), emissive);
}

void BatchRenderer::draw(gl::StateCache& state, size_t first, size_t count, const float model[16], bool lit3D,
                         GLuint fontTex) {
    if (count == 0) return;
    state.useProgram(prog_.id());
    state.bindTexture(kUnitFont, GL_TEXTURE_2D, fontTex);
    state.bindVertexArray(vao_[ring_].id());
    if (first != 0) {  // no base instance in ES 3.0: move the attribute pointers
        const GLsizei s = sizeof(Instance);
        const size_t o = first * sizeof(Instance);
        glBindBuffer(GL_ARRAY_BUFFER, vbo_[ring_].id());
        auto at = [o](size_t off) { return reinterpret_cast<const void*>(o + off); };
        glVertexAttribPointer(0, 4, GL_FLOAT, GL_FALSE, s, at(offsetof(Instance, ch)));
        glVertexAttribPointer(1, 2, GL_FLOAT, GL_FALSE, s, at(offsetof(Instance, rot)));
        glVertexAttribPointer(2, 4, GL_FLOAT, GL_FALSE, s, at(offsetof(Instance, p)));
        glVertexAttribPointer(3, 4, GL_FLOAT, GL_FALSE, s, at(offsetof(Instance, e)));
        glVertexAttribPointer(4, 4, GL_UNSIGNED_BYTE, GL_TRUE, s, at(offsetof(Instance, col)));
    }
    glUniformMatrix4fv(prog_.loc("uModel"), 1, GL_FALSE, model);
    glUniform1f(prog_.loc("u3D"), lit3D ? 1.0f : 0.0f);
    glUniform1f(prog_.loc("uFontMax"), Font::kMaxDist);
    glDrawArraysInstanced(GL_TRIANGLES, 0, 6, static_cast<GLsizei>(count));
    if (first != 0) {  // restore
        const GLsizei s = sizeof(Instance);
        auto at = [](size_t off) { return reinterpret_cast<const void*>(off); };
        glVertexAttribPointer(0, 4, GL_FLOAT, GL_FALSE, s, at(offsetof(Instance, ch)));
        glVertexAttribPointer(1, 2, GL_FLOAT, GL_FALSE, s, at(offsetof(Instance, rot)));
        glVertexAttribPointer(2, 4, GL_FLOAT, GL_FALSE, s, at(offsetof(Instance, p)));
        glVertexAttribPointer(3, 4, GL_FLOAT, GL_FALSE, s, at(offsetof(Instance, e)));
        glVertexAttribPointer(4, 4, GL_UNSIGNED_BYTE, GL_TRUE, s, at(offsetof(Instance, col)));
    }
}

}  // namespace trike::render::ui
