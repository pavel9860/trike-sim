#include "doctest/doctest.h"
#include "audio/synth.h"
#include "audio/triple_buffer.h"

#include <algorithm>
#include <atomic>
#include <cstdlib>
#include <new>
#include <chrono>
#include <cmath>
#include <complex>
#include <cstdio>
#include <vector>

using namespace trike::audio;

namespace {
constexpr double kPi = 3.14159265358979323846;

void fft(std::vector<std::complex<double>>& a) {  // in-place iterative radix-2 Cooley-Tukey
    const size_t n = a.size();
    for (size_t i = 1, j = 0; i < n; ++i) {
        size_t bit = n >> 1;
        for (; j & bit; bit >>= 1) j ^= bit;
        j ^= bit;
        if (i < j) std::swap(a[i], a[j]);
    }
    for (size_t len = 2; len <= n; len <<= 1) {
        const std::complex<double> w = std::polar(1.0, -2.0 * kPi / static_cast<double>(len));
        for (size_t i = 0; i < n; i += len) {
            std::complex<double> wk = 1.0;
            for (size_t k = 0; k < len / 2; ++k) {
                const auto u = a[i + k], v = a[i + k + len / 2] * wk;
                a[i + k] = u + v; a[i + k + len / 2] = u - v;
                wk *= w;
            }
        }
    }
}

struct Spectrum { std::vector<double> db; double binHz; };
Spectrum spectrum(const std::vector<float>& x, double fs) {
    const size_t n = x.size();
    std::vector<std::complex<double>> a(n);
    for (size_t i = 0; i < n; ++i) a[i] = x[i] * (0.5 - 0.5 * std::cos(2 * kPi * i / (n - 1)));
    fft(a);
    Spectrum s{std::vector<double>(n / 2), fs / static_cast<double>(n)};
    for (size_t i = 0; i < n / 2; ++i) s.db[i] = 20.0 * std::log10(std::abs(a[i]) + 1e-12);
    return s;
}
struct Peak { double hz, db; };
Peak peakIn(const Spectrum& s, double lo, double hi) {
    size_t i0 = static_cast<size_t>(lo / s.binHz), i1 = static_cast<size_t>(hi / s.binHz), best = i0;
    for (size_t i = i0; i <= i1; ++i) if (s.db[i] > s.db[best]) best = i;
    const double a = s.db[best - 1], b = s.db[best], c = s.db[best + 1];
    const double d = 0.5 * (a - c) / (a - 2 * b + c);   // parabolic interpolation
    return {(static_cast<double>(best) + d) * s.binHz, b};
}
double medianDb(const Spectrum& s, double lo, double hi) {
    std::vector<double> v(s.db.begin() + static_cast<long>(lo / s.binHz), s.db.begin() + static_cast<long>(hi / s.binHz));
    std::nth_element(v.begin(), v.begin() + static_cast<long>(v.size() / 2), v.end());
    return v[v.size() / 2];
}

MixGains only(int src) {
    MixGains g{0, 0, 0, 0};
    (src == 0 ? g.engine : src == 1 ? g.prop : src == 2 ? g.wind : g.ground) = 1.0f;
    return g;
}

std::vector<float> renderMono(SoundSynth& s, int warm, int n, int block = 480) {
    std::vector<float> tmp(static_cast<size_t>(block) * 2), out;
    out.reserve(static_cast<size_t>(n));
    int done = -warm;
    while (done < n) {
        s.render(tmp.data(), block, 1);
        for (int i = 0; i < block && done < n; ++i, ++done)
            if (done >= 0) out.push_back(tmp[static_cast<size_t>(i)]);
    }
    return out;
}

SoundParams engineParams(double rpm, int cyl, int strokes, double load) {
    SoundParams p;
    p.engineRunning = true;
    p.firingHz = firingFrequencyHz(rpm, cyl, strokes);
    p.load = load;
    p.roughness = 0.05;
    p.masterGain = 0.5;
    return p;
}
double rms(const std::vector<float>& x) {
    double s = 0;
    for (float v : x) s += static_cast<double>(v) * v;
    return std::sqrt(s / static_cast<double>(x.size()));
}
}  // namespace

TEST_CASE("firing and blade-pass frequency formulas") {
    // 912: 4 cylinders, 4-stroke (2 rev per cycle): f = rpm*4/120. 582: 2 cylinders, 2-stroke: f = rpm*2/60.
    CHECK(firingFrequencyHz(5800, 4, 4) == doctest::Approx(5800.0 * 4 / 120).epsilon(1e-12));
    CHECK(firingFrequencyHz(1400, 4, 4) == doctest::Approx(1400.0 * 4 / 120).epsilon(1e-12));
    CHECK(firingFrequencyHz(6500, 2, 2) == doctest::Approx(6500.0 * 2 / 60).epsilon(1e-12));
    CHECK(firingFrequencyHz(2000, 2, 2) == doctest::Approx(2000.0 * 2 / 60).epsilon(1e-12));
    CHECK(std::fabs(firingFrequencyHz(5800, 4, 4) - 193.3333333) < 1e-6);
    CHECK(std::fabs(bladePassFrequencyHz(5800 / 2.43, 3) - 119.3415638) < 1e-6);
    CHECK(firingFrequencyHz(-5, 4, 4) == 0.0);
    CHECK(bladePassFrequencyHz(2000, 0) == 0.0);
}

TEST_CASE("engine spectrum: peak at firing frequency within 2 % at several RPMs (912 and 582)") {
    const int n = 1 << 16;
    struct Case { const char* name; EngineSoundConfig cfg; double rpm, load; };
    const Case cases[] = {{"912", EngineSoundConfig::rotax912(), 1400, 0.05}, {"912", EngineSoundConfig::rotax912(), 2500, 0.2},
                          {"912", EngineSoundConfig::rotax912(), 4000, 0.5}, {"912", EngineSoundConfig::rotax912(), 5500, 1.0},
                          {"582", EngineSoundConfig::rotax582(), 2000, 0.05}, {"582", EngineSoundConfig::rotax582(), 4500, 0.5},
                          {"582", EngineSoundConfig::rotax582(), 6500, 1.0}};
    for (const Case& c : cases) {
        AudioConfig ac; ac.engine = c.cfg; ac.cockpit = only(0); ac.seed = 77;
        SoundSynth s(ac);
        s.setParams(engineParams(c.rpm, c.cfg.cylinders, c.cfg.strokes, c.load));
        const std::vector<float> x = renderMono(s, 24000, n);
        const Spectrum sp = spectrum(x, 48000);
        const double f = firingFrequencyHz(c.rpm, c.cfg.cylinders, c.cfg.strokes);
        const Peak pk = peakIn(sp, 0.85 * f, 1.15 * f);
        const double floorDb = medianDb(sp, 0.5 * f, 2.0 * f);
        const double err = std::fabs(pk.hz / f - 1.0);
        std::printf("[audio] %s %5.0f rpm: firing %.2f Hz, peak %.2f Hz (err %.3f %%), prominence %.1f dB, rms %.3f\n",
                    c.name, c.rpm, f, pk.hz, 100 * err, pk.db - floorDb, rms(x));
        CHECK(err < 0.02);
        CHECK(pk.db - floorDb > 15.0);
    }
}

TEST_CASE("propeller spectrum: blade-pass peak (and 2nd harmonic) within 2 % at several prop RPMs") {
    const int n = 1 << 16;
    for (double propRpm : {700.0, 1300.0, 2000.0, 2600.0}) {
        AudioConfig ac; ac.cockpit = only(1); ac.seed = 5;
        SoundSynth s(ac);
        SoundParams p; p.propRpm = propRpm; p.bladePassHz = bladePassFrequencyHz(propRpm, 3); p.load = 0.7; p.masterGain = 0.5;
        s.setParams(p);
        const std::vector<float> x = renderMono(s, 24000, n);
        const Spectrum sp = spectrum(x, 48000);
        const double f = p.bladePassHz;
        const Peak pk = peakIn(sp, 0.85 * f, 1.15 * f), pk2 = peakIn(sp, 1.85 * f, 2.15 * f);
        const double floorDb = medianDb(sp, 0.5 * f, 3.0 * f);
        std::printf("[audio] prop %4.0f rpm: BPF %.2f Hz, peak %.2f Hz (err %.3f %%), 2nd %.2f Hz, prominence %.1f dB\n",
                    propRpm, f, pk.hz, 100 * std::fabs(pk.hz / f - 1), pk2.hz, pk.db - floorDb);
        CHECK(std::fabs(pk.hz / f - 1.0) < 0.02);
        CHECK(std::fabs(pk2.hz / (2 * f) - 1.0) < 0.02);
        CHECK(pk.db - floorDb > 20.0);
    }
}

TEST_CASE("full cockpit mix: firing and blade-pass peaks both present") {
    const int n = 1 << 16;
    for (double rpm : {2500.0, 5000.0}) {
        SoundSynth s;
        SoundParams p = engineParams(rpm, 4, 4, rpm / 5800.0);
        p.propRpm = rpm / 2.43; p.bladePassHz = bladePassFrequencyHz(p.propRpm, 3);
        p.tas = 25; p.masterGain = 0.8;
        s.setParams(p);
        const Spectrum sp = spectrum(renderMono(s, 24000, n), 48000);
        const Peak fe = peakIn(sp, 0.93 * p.firingHz, 1.07 * p.firingHz);
        const Peak fb = peakIn(sp, 0.93 * p.bladePassHz, 1.07 * p.bladePassHz);
        std::printf("[audio] mix %4.0f rpm: firing %.2f -> %.2f Hz (%.1f dB over floor), BPF %.2f -> %.2f Hz (%.1f dB)\n", rpm,
                    p.firingHz, fe.hz, fe.db - medianDb(sp, 30, 400), p.bladePassHz, fb.hz, fb.db - medianDb(sp, 30, 400));
        CHECK(std::fabs(fe.hz / p.firingHz - 1) < 0.02);
        CHECK(std::fabs(fb.hz / p.bladePassHz - 1) < 0.02);
        CHECK(fe.db - medianDb(sp, 30, 400) > 10.0);
        CHECK(fb.db - medianDb(sp, 30, 400) > 10.0);
    }
}

TEST_CASE("limiter: hot input never exceeds ceiling, no NaN; quiet input is linear (limiter idle)") {
    AudioConfig ac;
    SoundSynth s(ac);
    SoundParams p = engineParams(5800, 4, 4, 1.0);
    p.propRpm = 2600; p.bladePassHz = 130; p.tas = 90; p.onGround = true; p.groundSpeed = 40; p.surfaceRoughness = 1;
    p.masterGain = 4.0;
    s.setParams(p);
    std::vector<float> buf(960);
    float peak = 0; bool finite = true; float minGain = 1;
    for (int b = 0; b < 400; ++b) {
        s.render(buf.data(), 480, 2);
        for (float v : buf) { finite &= std::isfinite(v); peak = std::max(peak, std::fabs(v)); }
        minGain = std::min(minGain, s.limiterGain());
    }
    std::printf("[audio] limiter: hot peak %.4f (ceiling %.2f), min limiter gain %.3f\n", peak, ac.ceiling, minGain);
    CHECK(finite);
    CHECK(peak <= ac.ceiling + 1e-6f);
    CHECK(minGain < 0.5f);
    SoundParams bad = p; bad.firingHz = std::nan(""); bad.tas = INFINITY; bad.load = -std::nan("");
    s.setParams(bad);
    for (int b = 0; b < 50; ++b) {
        s.render(buf.data(), 480, 2);
        for (float v : buf) finite &= std::isfinite(v);
    }
    CHECK(finite);

    SoundSynth q1(ac), q2(ac);
    SoundParams lo = engineParams(3000, 4, 4, 0.4); lo.tas = 20; lo.propRpm = 1250; lo.bladePassHz = 62.5;
    lo.masterGain = 0.05; q1.setParams(lo);
    lo.masterGain = 0.10; q2.setParams(lo);
    const auto y1 = renderMono(q1, 0, 48000), y2 = renderMono(q2, 0, 48000);
    double maxErr = 0;
    for (size_t i = 0; i < y1.size(); ++i) maxErr = std::max(maxErr, std::fabs(2.0 * y1[i] - y2[i]));
    CHECK(maxErr < 1e-5);
    CHECK(q2.limiterGain() == 1.0f);
}

TEST_CASE("continuity: block-size invariance, determinism, seeds, no zipper on parameter steps") {
    AudioConfig ac; ac.seed = 123;
    SoundParams p = engineParams(4200, 4, 4, 0.6);
    p.propRpm = 1730; p.bladePassHz = 86.5; p.tas = 28; p.onGround = true; p.groundSpeed = 10; p.surfaceRoughness = 0.5;
    const int total = 9600;
    auto run = [&](const std::vector<int>& blocks, uint64_t seed) {
        AudioConfig c = ac; c.seed = seed;
        SoundSynth s(c);
        s.setParams(p);
        std::vector<float> out(total * 2), tmp(total * 2);
        int pos = 0, bi = 0;
        while (pos < total) {
            const int b = std::min(blocks[static_cast<size_t>(bi++) % blocks.size()], total - pos);
            s.render(tmp.data(), b, 2);
            std::copy(tmp.begin(), tmp.begin() + 2 * b, out.begin() + 2 * pos);
            pos += b;
        }
        return out;
    };
    const auto a = run({480}, 123), b = run({7, 113, 1, 64, 999}, 123), c = run({total}, 123), d = run({480}, 124);
    CHECK(a == b);
    CHECK(a == c);
    CHECK(a != d);

    // Parameter steps at block boundaries (RPM ramp, load step, camera cut, gain step): the largest sample-to-sample
    // change must stay within that of steady full-power operation, and boundary steps must not stand out.
    SoundSynth s(ac);
    SoundParams q = engineParams(1400, 4, 4, 0.0);
    q.propRpm = 576; q.bladePassHz = 28.8; q.tas = 0;
    std::vector<float> buf(960);
    float maxStep = 0, maxBoundary = 0, prevR = 0;
    for (int blk = 0; blk < 300; ++blk) {
        const double rpm = std::min(5800.0, 1400.0 + 30.0 * blk);
        q.firingHz = firingFrequencyHz(rpm, 4, 4);
        q.load = blk < 100 ? 0.1 : 1.0;
        q.propRpm = rpm / 2.43; q.bladePassHz = bladePassFrequencyHz(q.propRpm, 3);
        q.tas = blk * 0.12;
        q.cameraExternal = (blk / 50) % 2;
        q.masterGain = blk == 200 ? 0.3 : 0.8;
        s.setParams(q);
        s.render(buf.data(), 480, 2);
        for (int i = 0; i < 480; ++i) {
            const float st = std::fabs(buf[2 * static_cast<size_t>(i) + 1] - (i == 0 ? prevR : buf[2 * static_cast<size_t>(i) - 1]));
            if (blk > 0) { maxStep = std::max(maxStep, st); if (i == 0) maxBoundary = std::max(maxBoundary, st); }
        }
        prevR = buf[959];
    }
    SoundSynth steady(ac);
    SoundParams f = q; f.cameraExternal = 0; f.masterGain = 0.8;
    steady.setParams(f);
    float steadyStep = 0;
    for (int blk = 0; blk < 200; ++blk) {
        steady.render(buf.data(), 480, 2);
        for (int i = 1; i < 480; ++i)
            if (blk > 20) steadyStep = std::max(steadyStep, std::fabs(buf[2 * static_cast<size_t>(i) + 1] - buf[2 * static_cast<size_t>(i) - 1]));
    }
    std::printf("[audio] continuity: max |dy| ramp run %.4f (block boundaries %.4f), steady full power %.4f\n", maxStep,
                maxBoundary, steadyStep);
    CHECK(maxStep < 1.5f * steadyStep);
    CHECK(maxBoundary < steadyStep);
}

TEST_CASE("wind level follows acoustic power ~ V^n; camera balance and pan; mono downmix") {
    auto windRms = [](double v, float n) {
        AudioConfig ac; ac.cockpit = only(2); ac.windExponent = n; ac.seed = 9;
        SoundSynth s(ac);
        SoundParams p; p.tas = v; p.masterGain = 0.3;
        s.setParams(p);
        return rms(renderMono(s, 4800, 48000 * 6));
    };
    for (float n : {5.0f, 6.0f}) {
        const double r = 20 * std::log10(windRms(30, n) / windRms(15, n));
        const double expect = 10 * n * std::log10(2.0);
        std::printf("[audio] wind V^%.0f: 15 -> 30 m/s level change %.2f dB (expected %.2f dB)\n", n, r, expect);
        CHECK(std::fabs(r - expect) < 1.0);
    }
    SoundParams p = engineParams(5000, 4, 4, 0.9);
    p.tas = 30; p.propRpm = 2058; p.bladePassHz = 102.9;
    auto stereo = [&](double cam, double pan, double& l, double& r) {
        SoundSynth s;
        SoundParams q = p; q.cameraExternal = cam; q.pan = pan;
        s.setParams(q);
        std::vector<float> b(960);
        double sl = 0, sr = 0;
        for (int k = 0; k < 200; ++k) {
            s.render(b.data(), 480, 2);
            if (k > 20) for (int i = 0; i < 480; ++i) { sl += b[2 * i] * b[2 * i]; sr += b[2 * i + 1] * b[2 * i + 1]; }
        }
        l = sl; r = sr;
    };
    double l0, r0, l1, r1;
    stereo(0.0, 1.0, l0, r0);
    stereo(1.0, 1.0, l1, r1);
    std::printf("[audio] balance: cockpit L/R %.2f dB, external pan right L/R %.2f dB\n", 10 * std::log10(l0 / r0), 10 * std::log10(l1 / r1));
    CHECK(std::fabs(10 * std::log10(l0 / r0)) < 1.0);   // cockpit: centred, pan ignored
    CHECK(10 * std::log10(r1 / l1) > 10.0);             // external: source to the right
    SoundSynth a, b;
    a.setParams(p); b.setParams(p);
    std::vector<float> st(960), mo(480);
    for (int k = 0; k < 10; ++k) {
        a.render(st.data(), 480, 2);
        b.render(mo.data(), 480, 1);
    }
    for (int i = 0; i < 480; ++i) CHECK(mo[i] == 0.5f * (st[2 * i] + st[2 * i + 1]));
}

TEST_CASE("triple buffer hands the newest value to the reader") {
    TripleBuffer<SoundParams> tb;
    SoundParams r;
    CHECK_FALSE(tb.read(r));
    SoundParams w; w.firingHz = 1; tb.write(w);
    w.firingHz = 2; tb.write(w);
    CHECK(tb.read(r));
    CHECK(r.firingHz == 2.0);
    CHECK_FALSE(tb.read(r));
    w.firingHz = 3; tb.write(w);
    CHECK(tb.read(r));
    CHECK(r.firingHz == 3.0);
}

TEST_CASE("benchmark: 10 ms stereo block at 48 kHz, all sources active") {
    SoundSynth s;
    SoundParams p = engineParams(5200, 4, 4, 0.9);
    p.propRpm = 2140; p.bladePassHz = 107; p.tas = 30; p.onGround = true; p.groundSpeed = 20; p.surfaceRoughness = 0.7;
    s.setParams(p);
    std::vector<float> buf(960);
    for (int k = 0; k < 50; ++k) s.render(buf.data(), 480, 2);
    const int blocks = 3000;
    std::vector<double> t(blocks);
    const auto t0 = std::chrono::steady_clock::now();
    for (int k = 0; k < blocks; ++k) {
        const auto a = std::chrono::steady_clock::now();
        s.render(buf.data(), 480, 2);
        t[static_cast<size_t>(k)] = std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - a).count();
    }
    const double avg = std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t0).count() / blocks;
    std::sort(t.begin(), t.end());
    std::printf("[audio] render 480 frames stereo (10 ms @ 48 kHz): avg %.1f us, p50 %.1f, p99 %.1f, max %.1f us "
                "(%.2f %% of real time)\n", avg, t[blocks / 2], t[blocks * 99 / 100], t.back(), avg / 100.0);
    CHECK(avg < 1000.0);
}

namespace {
std::atomic<long> gAllocs{0};
}  // namespace
void* operator new(std::size_t n) {
    gAllocs.fetch_add(1, std::memory_order_relaxed);
    if (void* p = std::malloc(n ? n : 1)) return p;
    throw std::bad_alloc();
}
void operator delete(void* p) noexcept { std::free(p); }
void operator delete(void* p, std::size_t) noexcept { std::free(p); }

TEST_CASE("render: no heap allocation in the audio callback; engine silent when stopped; load brightens") {
    SoundSynth s;
    SoundParams p = engineParams(5000, 4, 4, 1.0);
    p.propRpm = 2058; p.bladePassHz = 102.9; p.tas = 28; p.masterGain = 0.8;
    s.setParams(p);
    float buf[960];
    const long before = gAllocs.load();
    double sum2 = 0; float minG = 1;
    for (int k = 0; k < 300; ++k) {
        s.render(buf, 480, 2);
        if (k > 50) { for (float v : buf) sum2 += static_cast<double>(v) * v; minG = std::min(minG, s.limiterGain()); }
    }
    CHECK(gAllocs.load() == before);
    const double mixRms = std::sqrt(sum2 / (249.0 * 960.0));
    std::printf("[audio] cockpit full power mix: rms %.3f (%.1f dBFS), min limiter gain %.3f\n", mixRms,
                20 * std::log10(mixRms), minG);
    CHECK(mixRms > 0.05);
    CHECK(mixRms < 0.5);

    AudioConfig ac; ac.cockpit = only(0);
    SoundSynth off(ac);
    SoundParams q = engineParams(0, 4, 4, 0.0); q.engineRunning = false;
    off.setParams(q);
    CHECK(rms(renderMono(off, 4800, 48000)) < 1e-6);

    // Load-dependent brightness: share of energy above 600 Hz relative to total, same RPM.
    auto hfShareDb = [&](const EngineSoundConfig& ec, double rpm, double load) {
        AudioConfig c2 = ac; c2.engine = ec;
        SoundSynth e(c2);
        e.setParams(engineParams(rpm, ec.cylinders, ec.strokes, load));
        const Spectrum sp = spectrum(renderMono(e, 24000, 1 << 15), 48000);
        double hi = 0, all = 0;
        for (size_t i = 1; i < sp.db.size(); ++i) {
            const double pw = std::pow(10.0, sp.db[i] / 10.0);
            all += pw;
            if (static_cast<double>(i) * sp.binHz > 600.0) hi += pw;
        }
        return 10 * std::log10(hi / all);
    };
    for (const EngineSoundConfig& ec : {EngineSoundConfig::rotax912(), EngineSoundConfig::rotax582()}) {
        const double h0 = hfShareDb(ec, 4000, 0.1), h1 = hfShareDb(ec, 4000, 1.0);
        std::printf("[audio] %d-cyl %d-stroke 4000 rpm energy share > 600 Hz: load 0.1 %.1f dB, load 1.0 %.1f dB\n",
                    ec.cylinders, ec.strokes, h0, h1);
        CHECK(h1 - h0 > 6.0);
    }
}
