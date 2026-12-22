// Stroke font turned into a signed distance atlas at start-up, and the instanced 2D batch that draws text and
// shapes (used by the HUD in pixels and by the dashboard instruments in panel metres).
//
// Glyphs are polylines on an 8 x 12 grid (y up, baseline 0); a point is two characters in 0-9, a-c.
#pragma once
#include <cstdint>
#include <string>
#include <vector>

#include "render/gl/objects.h"
#include "render/shaders/shader_lib.h"

namespace trike::render::ui {

struct Color {
    uint8_t r = 255, g = 255, b = 255, a = 255;
    constexpr Color alpha(float k) const { return {r, g, b, static_cast<uint8_t>(static_cast<float>(a) * k)}; }
};

class Font {
public:
    static const char* strokes(char c);  // nullptr: unsupported character
    // Distance from a grid point to the nearest stroke of c, in grid units (large if c has no strokes).
    static float strokeDistance(char c, float x, float y);

    bool build(std::string* log);  // rasterises and uploads the atlas (needs a context)
    void reset() { tex_.reset(); }
    GLuint texture() const { return tex_.id(); }
    double buildMs() const { return buildMs_; }
    void uv(char c, float out[4]) const;  // u0, v(bottom), u1, v(top) of the glyph cell

    static constexpr float kMargin = 3.0f;  // grid units around the glyph box in an atlas cell
    static constexpr float kMaxDist = 4.0f;  // grid units encoded as 1.0

private:
    gl::Texture tex_;
    double buildMs_ = 0.0;
};

// One instance of the ui vertex shader.
struct Instance {
    float ch[4];   // centre x, y, half width, half height
    float rot[2];  // local x axis
    float p[4];    // x = shape type
    float e[4];
    Color col;
};

enum class Align { Left, Centre, Right };

class Batch {
public:
    explicit Batch(size_t capacity);
    void clear() { n_ = 0; }
    // yDown: screen pixels (angles stay clockwise from the screen's up direction).
    void setYDown(bool yDown) { yDown_ = yDown; }
    const Instance* data() const { return v_.data(); }
    size_t size() const { return n_; }
    size_t capacity() const { return v_.size(); }

    // Rounded rectangle; stroke > 0 draws only the outline, that wide, inside the edge.
    void rect(float cx, float cy, float hw, float hh, float radius, Color c, float stroke = 0.0f);
    // Rounded rectangle clipped to the part below `level` (0 bottom .. 1 top), for slider fills.
    void fill(float cx, float cy, float hw, float hh, float radius, float level, Color c);
    void circle(float cx, float cy, float radius, Color c, float stroke = 0.0f);
    void line(float x0, float y0, float x1, float y1, float w0, float w1, Color c);  // half widths
    void arc(float cx, float cy, float radius, float halfWidth, float a0, float a1, Color c);  // radians from up, cw
    void triangle(float cx, float cy, float radius, float angle, Color c);  // points up at angle 0
    // Soft radial spot: full colour at the centre fading to nothing at (hw, hh) (glass glare, shade).
    void glow(float cx, float cy, float hw, float hh, float angle, Color c);
    // size = cap height; returns the width. weight = stroke half width relative to size.
    float text(const Font& font, float x, float y, float size, const char* str, Color c, Align align = Align::Left,
               float weight = 0.075f);
    static float textWidth(float size, const char* str);

private:
    Instance* push(float cx, float cy, float hw, float hh, float type);
    std::vector<Instance> v_;
    size_t n_ = 0;
    bool yDown_ = false;
};

// GPU side of a batch: program, VAO and a ring of instance buffers. Draws are premultiplied-alpha.
class BatchRenderer {
public:
    // sceneShadowGlsl must define float sceneShadow(vec3 p); extra defines the samplers it needs.
    bool init(const char* name, const std::string& sceneShadowGlsl, size_t capacity, std::string* log);
    void reset();
    gl::Program& program() { return prog_; }
    // Uploads the instances. Call once per frame, then draw() any sub-ranges.
    void upload(const Batch& b);
    void draw(gl::StateCache& state, size_t first, size_t count, const float model[16], bool lit3D, GLuint fontTex);
    void setNormal(float x, float y, float z, float emissive);

private:
    static constexpr int kRing = 3, kUnitFont = 8;
    gl::Program prog_;
    gl::Buffer vbo_[kRing];
    gl::VertexArray vao_[kRing];
    int ring_ = 0;
};

}  // namespace trike::render::ui
