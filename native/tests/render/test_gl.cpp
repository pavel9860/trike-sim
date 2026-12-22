#include <chrono>
#include <initializer_list>
#include <cstring>
#include <vector>
#include "gl_fixture.h"
#include "render/gl/objects.h"
#include "render/gl/timer.h"
#include "render/shaders/shader_lib.h"

using namespace trike;
using namespace trike::render;

TEST_CASE("gl: headless EGL context is GLES 3.x and capabilities are queried") {
    REQUIRE(test::context().valid());
    const gl::Caps& c = test::caps();
    CHECK(c.major >= 3);
    CHECK(c.maxTextureSize >= 2048);   // ES 3.0 minimum
    CHECK(c.max3DTextureSize >= 256);  // ES 3.0 minimum
    CHECK(c.maxUniformBlockSize >= 16384);
    CHECK(c.maxTextureUnits >= 32);
    MESSAGE("GL: " << c.version << " | " << c.renderer << " | surfaceless=" << test::context().surfaceless());
    MESSAGE("ext: half-float RT=" << c.colorBufferHalfFloat << " float RT=" << c.colorBufferFloat
                                  << " timer=" << c.timerQuery << " clipControl=" << c.clipControl
                                  << " MSRTT=" << c.msaaRenderToTexture << " ASTC=" << c.astcLdr);
}

TEST_CASE("gl: every shader program compiles and links as GLSL ES 3.00 in every define combination") {
    REQUIRE(test::context().valid());
    const char* combos[] = {"", "#define DEPTH_LOG 1\n", "#define DEPTH_REVERSED 1\n",
                            "#define DEPTH_LOG 1\n#define OUTPUT_HDR 1\n"};
    int n = 0;
    const shaderlib::NamedProgram* progs = shaderlib::programs(&n);
    CHECK(n >= 5);
    CHECK(std::strncmp(shaderlib::snippet(shaderlib::Snippet::Header), "#version 300 es\n", 16) == 0);
    int built = 0;
    const auto t0 = std::chrono::steady_clock::now();
    for (const char* defs : combos) {
        shaderlib::setGlobalDefines(defs);
        for (int i = 0; i < n; ++i) {
            gl::Program p;
            std::string log;
            const bool ok = shaderlib::buildProgram(p, progs[i].name, progs[i].vs, progs[i].fs, "", &log,
                                                    progs[i].integrator);
            INFO(progs[i].name << " defs=[" << defs << "]\n" << log);
            CHECK(ok);
            CHECK(log.empty());
            built += ok;
            GLint blocks = 0;
            glGetProgramiv(p.id(), GL_ACTIVE_UNIFORM_BLOCKS, &blocks);
            CHECK(blocks == 1);  // every program reads the shared Frame block
        }
    }
    const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    MESSAGE("built " << built << " programs in " << ms << " ms (" << ms / built << " ms each, llvmpipe)");
    shaderlib::setGlobalDefines("");
    CHECK(gl::check("shader build"));
}

TEST_CASE("gl: a GLSL ES 3.10 construct is rejected (validates that 3.00 rules are enforced)") {
    REQUIRE(test::context().valid());
    const char* vs[] = {"#version 300 es\nlayout(binding = 0) uniform sampler2D s;\nvoid main(){ gl_Position = texture(s, vec2(0.0)); }\n"};
    const char* fs[] = {"#version 300 es\nprecision mediump float;\nout vec4 o;\nvoid main(){ o = vec4(1.0); }\n"};
    gl::Program p;
    std::string log;
    CHECK_FALSE(p.build(vs, 1, fs, 1, &log, "es31_binding"));
    CHECK(log.find("vertex shader") != std::string::npos);
    CHECK(log.find("   1: #version 300 es") != std::string::npos);  // numbered source in the log
    glGetError();
}

TEST_CASE("gl: uniform cache, buffers, VAO and texture formats") {
    REQUIRE(test::context().valid());
    shaderlib::setGlobalDefines("");
    gl::Program p;
    REQUIRE(shaderlib::buildProgram(p, "test_mesh", shaderlib::kTestMeshVS, shaderlib::kTestMeshFS));
    const GLint a = p.loc("uAlbedo");
    CHECK(a >= 0);
    CHECK(p.loc("uAlbedo") == a);
    CHECK(p.loc("doesNotExist") == -1);

    const float verts[] = {0, 0, 0, 0, 1, 0, 1, 0, 0, 0, 1, 0, 0, 1, 0, 0, 1, 0};
    const uint16_t idx[] = {0, 1, 2};
    gl::Buffer vbo, ibo;
    vbo.create(GL_ARRAY_BUFFER, sizeof verts, verts);
    ibo.create(GL_ELEMENT_ARRAY_BUFFER, sizeof idx, idx);
    gl::VertexArray vao;
    vao.create();
    vao.attrib(0, vbo, 3, GL_FLOAT, false, 24, 0);
    vao.attrib(1, vbo, 3, GL_FLOAT, false, 24, 12);
    vao.indices(ibo);
    vbo.update(0, 12, verts, true);
    glBindVertexArray(0);
    CHECK(gl::check("buffers"));

    gl::Caps none = test::caps();
    none.colorBufferFloat = none.colorBufferHalfFloat = none.textureFloatLinear = false;
    CHECK(gl::isColorRenderable(GL_RGBA8, none));
    CHECK(gl::isColorRenderable(GL_SRGB8_ALPHA8, none));
    CHECK_FALSE(gl::isColorRenderable(GL_RGBA16F, none));
    CHECK(gl::isFilterable(GL_RGBA16F, none));
    CHECK_FALSE(gl::isFilterable(GL_RGBA32F, none));
    CHECK_FALSE(gl::isColorRenderable(GL_DEPTH_COMPONENT24, none));
    gl::Caps half = none;
    half.colorBufferHalfFloat = true;
    CHECK(gl::isColorRenderable(GL_RGBA16F, half));
    CHECK_FALSE(gl::isColorRenderable(GL_R11F_G11F_B10F, half));

    for (GLenum f : {GL_RGBA8, GL_SRGB8_ALPHA8, GL_RGBA16F, GL_R11F_G11F_B10F, GL_RGB10_A2}) {
        gl::Texture t;
        CHECK(t.create2D(f, 64, 32, 0));
        if (!gl::isColorRenderable(f, test::caps())) continue;
        gl::Framebuffer fb;
        fb.create();
        fb.attachColor(t);
        CHECK(fb.complete());
    }
    gl::Texture t3;
    CHECK(t3.create3D(GL_RGBA16F, 32, 32, 16));
    gl::Framebuffer fb3;
    fb3.create();
    fb3.attachColor(t3, 0, 0, 7);
    CHECK(fb3.complete());
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
    CHECK(gl::check("textures"));
}

TEST_CASE("gl: offscreen target clear, depth invalidate, RGBA8 readback and PNG") {
    REQUIRE(test::context().valid());
    OffscreenTarget t;
    REQUIRE(t.create(96, 64));
    t.bind();
    glClearColor(0.25f, 0.5f, 0.75f, 1.0f);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    const GLenum disc[] = {GL_DEPTH_ATTACHMENT};
    gl::Framebuffer& fb = const_cast<gl::Framebuffer&>(t.fbo());
    fb.invalidate(disc, 1);
    std::vector<uint8_t> px;
    t.read(px);
    REQUIRE(px.size() == 96u * 64u * 4u);
    CHECK(std::abs(px[0] - 64) <= 1);
    CHECK(std::abs(px[1] - 128) <= 1);
    CHECK(std::abs(px[2] - 191) <= 1);
    CHECK(px[3] == 255);
    CHECK(t.savePng(std::string(test::outDir()) + "/clear_test.png"));
    CHECK(gl::check("offscreen"));
}

TEST_CASE("gl: state cache skips redundant calls") {
    REQUIRE(test::context().valid());
    gl::StateCache s;
    s.invalidate();
    s.depth(true, true, gl::DepthFunc::LEqual);
    s.blend(gl::Blend::Alpha);
    s.cull(gl::Cull::Back);
    s.viewport(0, 0, 10, 10);
    const int first = s.stateChanges();
    CHECK(first == 6);
    for (int i = 0; i < 10; ++i) {
        s.depth(true, true, gl::DepthFunc::LEqual);
        s.blend(gl::Blend::Alpha);
        s.cull(gl::Cull::Back);
        s.viewport(0, 0, 10, 10);
    }
    CHECK(s.stateChanges() == first);
    s.blend(gl::Blend::Off);
    s.cull(gl::Cull::Off);
    CHECK(s.stateChanges() == first + 2);
    GLboolean b = GL_TRUE;
    glGetBooleanv(GL_BLEND, &b);
    CHECK(b == GL_FALSE);
}

TEST_CASE("gl: pass timer reports GPU (EXT_disjoint_timer_query) or CPU times") {
    REQUIRE(test::context().valid());
    OffscreenTarget t;
    REQUIRE(t.create(256, 256));
    gl::PassTimer timer;
    timer.init(test::caps());
    for (int f = 0; f < 6; ++f) {
        timer.beginFrame();
        timer.begin(0);
        t.bind();
        glClear(GL_COLOR_BUFFER_BIT);
        timer.end();
        timer.endFrame();
    }
    timer.flushBlocking();
    CHECK(timer.ms(0) >= 0.0);
    CHECK(timer.frameMs() >= 0.0);
    MESSAGE("timer gpu=" << timer.gpu() << " clear 256^2: " << timer.ms(0) << " ms");
    timer.shutdown();
    CHECK(gl::check("timer"));
}
