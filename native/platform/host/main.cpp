// Headless runner: flies the game with the autopilot, writes screenshots and prints frame statistics.
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

#include "app/game.h"
#include "render/renderer.h"
#include "autopilot.h"
#include "render/gl/gl.h"
#include "render/headless.h"

namespace {

using namespace trike;

struct Options {
    GameConfig cfg;
    int width{1600}, height{720};
    double seconds{5.0}, warmup{0.0}, shotEvery{0.0}, bank{0.0}, headYaw{0.0}, headPitch{0.0};
    float dpi{270.0f};
    Game::CameraMode camera{Game::CameraMode::Cockpit};
    bool circuit{false}, bench{false};
    std::string out{"/tmp/render_out/host"};
};

int usage() {
    std::puts("trike_host [--seed N] [--time H] [--wind MS] [--wind-from DEG] [--engine 912|582] [--quality low|medium|high]\n"
              "           [--air | --circuit] [--bank DEG] [--camera cockpit|chase|orbit] [--look YAW PITCH (-1..1)]\n"
              "           [--size W H] [--skip S (simulate without drawing first)] [--debug PARTS (switch off, see DebugOptions)] [--seconds S] [--shot-every S]\n"
              "           [--bench] [--out PREFIX]\n"
              "Writes PREFIX_<n>.png every --shot-every seconds and at the end.");
    return 2;
}

bool parse(int argc, char** argv, Options* o) {
    o->cfg.dataDir = "/tmp";
    for (int i = 1; i < argc; ++i) {
        const std::string a = argv[i];
        auto has = [&](int n) { return i + n < argc; };
        auto num = [&] { return std::atof(argv[++i]); };
        if (a == "--air") o->cfg.startInAir = true;
        else if (a == "--circuit") o->circuit = true;
        else if (a == "--bench") o->bench = true;
        else if (!has(1)) return false;
        else if (a == "--seed") o->cfg.seed = std::strtoull(argv[++i], nullptr, 10);
        else if (a == "--time") o->cfg.timeOfDayH = num();
        else if (a == "--wind") o->cfg.windSpeed10m = num();
        else if (a == "--wind-from") o->cfg.windFromDeg = num();
        else if (a == "--engine") o->cfg.engineType = static_cast<int>(num());
        else if (a == "--bank") o->bank = num() * kDeg;
        else if (a == "--skip") o->warmup = num();
        else if (a == "--debug" && i + 1 < argc) render::debugOptions().skip = std::string(",") + argv[++i] + ",";
        else if (a == "--seconds") o->seconds = num();
        else if (a == "--shot-every") o->shotEvery = num();
        else if (a == "--out") o->out = argv[++i];
        else if (a == "--size" && has(2)) { o->width = static_cast<int>(num()); o->height = static_cast<int>(num()); }
        else if (a == "--look" && has(2)) { o->headYaw = num(); o->headPitch = num(); }
        else if (a == "--quality") {
            const std::string q = argv[++i];
            o->cfg.quality = q == "low" ? QualityTier::Low : (q == "high" ? QualityTier::High : QualityTier::Medium);
        } else if (a == "--camera") {
            const std::string c = argv[++i];
            o->camera = c == "chase" ? Game::CameraMode::Chase : (c == "orbit" ? Game::CameraMode::Orbit : Game::CameraMode::Cockpit);
        } else return false;
    }
    return o->width > 0 && o->height > 0;
}

}  // namespace

int main(int argc, char** argv) {
    Options o;
    if (!parse(argc, argv, &o)) return usage();
    render::HeadlessContext ctx;
    render::OffscreenTarget target;
    std::string err;
    if (!ctx.create(&err) || !target.create(o.width, o.height)) {
        std::fprintf(stderr, "no GL context: %s\n", err.c_str());
        return 1;
    }
    Game g;
    if (!g.init(o.cfg, o.width, o.height, o.dpi, &err)) {
        std::fprintf(stderr, "start failed: %s\n", err.c_str());
        return 1;
    }
    const Game::Startup st = g.startup();
    std::printf("world %.0f ms (%s), GL %.0f ms\n", st.worldMs, st.worldFromCache ? "cache" : "generated", st.glMs);
    g.setCameraMode(o.camera);
    g.setDynamicResolution(false);

    host::CircuitAutopilot ap(o.circuit ? host::CircuitAutopilot::kStart : host::CircuitAutopilot::kCruise);
    ap.setCruise(o.bank);
    if (o.circuit || o.cfg.startInAir) g.setControlSource(&ap);
    g.runSteps(static_cast<int>(o.warmup * Game::kStepsPerSecond));
    if (o.headYaw != 0.0 || o.headPitch != 0.0) {
        const input::TouchLayout& l = g.touchLayout();
        const double x = 0.5 * (l.lookZone.x0 + l.lookZone.x1), y = 0.5 * (l.lookZone.y0 + l.lookZone.y1);
        g.onTouch({input::TouchType::Down, 1, x, y});
        g.onTouch({input::TouchType::Move, 1, x + o.headYaw * l.lookRadiusPx, y - o.headPitch * l.lookRadiusPx});
    }

    double now = 0.0, nextShot = o.shotEvery, cpu = 0.0, gpu = 0.0;
    int shot = 0;
    const int frames = static_cast<int>(o.seconds * 60.0);
    auto save = [&] {
        const std::string path = o.out + "_" + std::to_string(shot++) + ".png";
        if (target.savePng(path)) std::printf("%s\n", path.c_str());
    };
    for (int i = 0; i < frames; ++i) {
        target.bind();
        g.frame(now += 1.0 / 60.0);
        const Game::Stats s = g.stats();
        cpu += s.renderCpuMs;
        gpu += s.gpuMs;
        if (o.shotEvery > 0.0 && now >= nextShot) {
            nextShot += o.shotEvery;
            save();
        }
    }
    save();
    const Game::Stats s = g.stats();
    const Telemetry& t = g.aircraft().telemetry();
    std::printf("t %.0f s: ias %.1f m/s, agl %.0f m, vs %.1f m/s, rpm %.0f\n", g.simTime(), t.ias, t.agl, t.vs, t.power.rpm);
    std::printf("draws %d, triangles %lld, sim %.2f ms\n", s.draws, s.tris, s.simMsPerFrame);
    if (o.bench && frames > 0) std::printf("mean of %d frames: cpu %.2f ms, gpu %.2f ms\n", frames, cpu / frames, gpu / frames);
    if (!gl::check("trike_host")) return 1;
    g.shutdown();
    return 0;
}
