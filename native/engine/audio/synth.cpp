#include "audio/synth.h"

#include <cmath>

#include "core/math.h"
#include "core/rng.h"

#if defined(__SSE__)
#include <xmmintrin.h>
#endif

namespace trike::audio {

double firingFrequencyHz(double rpm, int cylinders, int strokes) {
    if (!(rpm > 0.0) || cylinders <= 0 || strokes <= 0) return 0.0;
    return rpm / 60.0 * cylinders * 2.0 / strokes;
}

double bladePassFrequencyHz(double propRpm, int blades) {
    if (!(propRpm > 0.0) || blades <= 0) return 0.0;
    return propRpm / 60.0 * blades;
}

namespace {

using dsp::kPiF;

// Denormals stall some FPUs badly in decaying filters: flush them to zero while rendering.
class FlushToZero {
public:
#if defined(__aarch64__)
    FlushToZero() {
        __asm__ __volatile__("mrs %0, fpcr" : "=r"(old_));
        __asm__ __volatile__("msr fpcr, %0" : : "r"(old_ | (1ull << 24)));
    }
    ~FlushToZero() { __asm__ __volatile__("msr fpcr, %0" : : "r"(old_)); }

private:
    unsigned long long old_{0};
#elif defined(__SSE__)
    FlushToZero() : old_(_mm_getcsr()) { _mm_setcsr(old_ | 0x8040u); }
    ~FlushToZero() { _mm_setcsr(old_); }

private:
    unsigned old_;
#else
    FlushToZero() {}  // nothing to do on this architecture
#endif
};

float fin(double x, double lo, double hi) {
    return std::isfinite(x) ? static_cast<float>(clamp(x, lo, hi)) : static_cast<float>(lo > 0.0 ? lo : 0.0);
}
float clampf(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }
float wrap01(float x) { return x - std::floor(x); }

// Calibration of the source levels (full power, 1.0 = full scale).
constexpr float kEngineLevel = 0.42f;
constexpr float kPropLevel = 0.13f;
constexpr float kWindLevel = 0.11f;  // rms at 30 m/s
constexpr float kWindRefMps = 30.0f;

}  // namespace

SoundSynth::SoundSynth(const AudioConfig& cfg) : cfg_(cfg) {
    if (cfg_.engine.cylinders < 1) cfg_.engine.cylinders = 1;
    if (cfg_.engine.cylinders > kMaxCyl) cfg_.engine.cylinders = kMaxCyl;
    Rng rng(cfg_.seed, 0xa0d10);
    auto seed = [&rng](dsp::Noise& n) { n.s = rng.next() | 1u; };
    seed(nEvent_); seed(nEngine_); seed(nProp_); seed(nWind_[0]); seed(nWind_[1]); seed(nGust_); seed(nGround_);
    // Unequal cylinders and headers: the source of the half-order burble.
    constexpr float amp[kMaxCyl] = {1.0f, 0.86f, 1.07f, 0.93f};
    constexpr float off[kMaxCyl] = {0.0f, 0.035f, -0.02f, 0.015f};
    for (int i = 0; i < kMaxCyl; ++i) {
        cylAmp_[i] = amp[i];
        cylOffset_[i] = off[i];
    }
    // Propeller tone: blade-pass harmonics, richer under load (thicker pressure pulse from the pylon wake).
    constexpr float low[6] = {1.0f, 0.45f, 0.2f, 0.09f, 0.04f, 0.02f};
    constexpr float high[6] = {1.0f, 0.7f, 0.48f, 0.32f, 0.22f, 0.15f};
    for (int i = 0; i <= kTable; ++i) {
        const float ph = static_cast<float>(i) / kTable;
        sine_[i] = std::sin(2.0f * kPiF * ph);
        float a = 0.0f, b = 0.0f;
        for (int k = 0; k < 6; ++k) {
            const float s = std::sin(2.0f * kPiF * (ph * static_cast<float>(k + 1) + 0.13f * static_cast<float>(k * k)));
            a += low[k] * s;
            b += high[k] * s;
        }
        propLow_[i] = a;
        propHigh_[i] = b;
    }
    setSampleRate(cfg_.sampleRate);
}

void SoundSynth::setSampleRate(int hz) {
    fs_ = static_cast<float>(hz < 8000 ? 8000 : (hz > 192000 ? 192000 : hz));
    delayLen_ = static_cast<int>(clampf(cfg_.engine.pipeDelayMs * 1e-3f * fs_, 1.0f, static_cast<float>(kDelay - 1)));
    res1_.set(cfg_.engine.res1Hz, cfg_.engine.res1Q, fs_);
    res2_.set(cfg_.engine.res2Hz, cfg_.engine.res2Q, fs_);
    intake_.set(520.0f, 1.2f, fs_);
    radiation_.cutoff(55.0f, fs_);
    propBand_.set(700.0f, 0.8f, fs_);
    bump_.set(70.0f, 2.0f, fs_);
    for (int i = 0; i < 2; ++i) {
        windBody_[i].cutoff(420.0f, fs_);
        windHiss_[i].cutoff(2600.0f, fs_);
        windLow_[i].cutoff(45.0f, fs_);
    }
    gust_.cutoff(1.5f, fs_ / kBlock);
    tyre_.cutoff(190.0f, fs_);
    thumpNoise_.cutoff(350.0f, fs_);
    buffetLp_.cutoff(85.0f, fs_);
    buffetMod_.cutoff(9.0f, fs_);
    dcR_ = 1.0f - 2.0f * kPiF * 18.0f / fs_;
    limRelease_ = 1.0f - std::exp(-static_cast<float>(kBlock) / (0.15f * fs_));
}

float SoundSynth::sine(float phase) const {
    const float x = phase * kTable;
    const int i = static_cast<int>(x);
    return sine_[i] + (sine_[i + 1] - sine_[i]) * (x - static_cast<float>(i));
}

// Soft knee above 80 % of the ceiling; the returned gain never lets `peak` exceed the ceiling.
float SoundSynth::limiterTarget(float peak) const {
    const float thr = 0.8f * cfg_.ceiling, room = cfg_.ceiling - thr;
    if (!(peak > thr)) return 1.0f;
    return (thr + room * std::tanh((peak - thr) / room)) / peak;
}

SoundSynth::Gains SoundSynth::gainsFor(const Ctl& c) const {
    Gains g;
    const EngineSoundConfig& e = cfg_.engine;
    const float turning = clampf(c.firing / 20.0f, 0.0f, 1.0f);
    const float loud = 0.3f + 0.7f * c.load;
    g.engine = kEngineLevel * (c.run * loud + (1.0f - c.run) * turning * (0.06f + 0.1f * c.crank));
    g.comb = c.run * (0.04f + 0.5f * c.load * c.load);
    g.intake = kEngineLevel * turning * c.run * (0.02f + 0.16f * c.load);
    g.direct = 0.015f + 0.55f * c.load * c.load;
    g.mech = turning * (0.0012f + 0.004f * c.load) * (e.strokes == 4 ? 1.0f : 0.7f);
    g.starter = 0.05f * c.crank;
    const float tip = clampf(c.propRpm / 2600.0f, 0.0f, 1.3f);
    g.propTone = kPropLevel * std::pow(tip, 1.7f) * (0.45f + 0.55f * c.load);
    g.propNoise = 0.22f * g.propTone;
    g.propMix = c.load;
    // Amplitude ~ V^(n/2); exactly zero in still air.
    g.wind = c.tas > 0.0f ? kWindLevel * std::pow(c.tas / kWindRefMps, 0.5f * cfg_.windExponent) : 0.0f;
    g.whistle = 0.09f * clampf((c.tas - 12.0f) / 18.0f, 0.0f, 1.0f);
    const float speed = clampf(c.roll / 20.0f, 0.0f, 1.5f);
    g.tyre = std::sqrt(speed) * speed * (0.04f + 0.16f * c.grass);
    g.buffet = 0.2f * c.buffet;
    const float x = c.external, y = 1.0f - x;
    g.mixEngine = y * cfg_.cockpit.engine + x * cfg_.external.engine;
    g.mixProp = y * cfg_.cockpit.prop + x * cfg_.external.prop;
    g.mixWind = y * cfg_.cockpit.wind + x * cfg_.external.wind;
    g.mixGround = y * cfg_.cockpit.ground + x * cfg_.external.ground;
    // Constant-power pan. Cockpit: the engine is behind the pilot, so turning the head right brings it to the
    // right ear. External: follow the aircraft's direction on screen.
    const float pan = y * 0.35f * std::sin(c.headYaw) + x * 0.85f * c.pan;
    g.left = 1.41421356f * std::cos(0.25f * kPiF * (1.0f + pan));
    g.right = 1.41421356f * std::sin(0.25f * kPiF * (1.0f + pan));
    g.master = c.master;
    return g;
}

// Once per block: pick up new parameters and move the smoothed controls towards them.
void SoundSynth::control() {
    mailbox_.read(p_);
    Ctl t;
    t.firing = fin(p_.firingHz, 0.0, 600.0);
    t.load = fin(p_.load, 0.0, 1.0);
    t.rough = fin(p_.roughness, 0.0, 1.0);
    t.run = p_.engineRunning ? 1.0f : 0.0f;
    t.crank = p_.cranking ? 1.0f : 0.0f;
    t.propRpm = fin(p_.propRpm, 0.0, 4000.0);
    t.bpf = fin(p_.bladePassHz, 0.0, 600.0);
    t.tas = fin(p_.tas, 0.0, 80.0);
    t.roll = p_.onGround ? fin(p_.groundSpeed, 0.0, 60.0) : 0.0f;
    t.grass = fin(p_.surfaceRoughness, 0.0, 1.0);
    t.buffet = fin(p_.stallBuffet, 0.0, 1.0);
    t.external = fin(p_.cameraExternal, 0.0, 1.0);
    t.pan = fin(p_.pan, -1.0, 1.0);
    t.headYaw = fin(p_.headYaw, -10.0, 10.0);
    t.master = fin(p_.masterGain, 0.0, 4.0);
    if (!started_) {  // start at the first state instead of sweeping up to it
        c_ = t;
        g_ = gainsFor(c_);
        touchdowns_ = p_.touchdownCount;
        started_ = true;
    }
    const float blockS = static_cast<float>(kBlock) / fs_;
    auto glide = [blockS](float& v, float target, float tau) {
        v += (target - v) * (1.0f - std::exp(-blockS / tau));
        if (std::fabs(target - v) < 1e-6f) v = target;
    };
    glide(c_.firing, t.firing, 0.03f);
    glide(c_.load, t.load, 0.05f);
    glide(c_.rough, t.rough, 0.1f);
    glide(c_.run, t.run, t.run > c_.run ? 0.04f : 0.09f);
    glide(c_.crank, t.crank, 0.03f);
    glide(c_.propRpm, t.propRpm, 0.03f);
    glide(c_.bpf, t.bpf, 0.03f);
    glide(c_.tas, t.tas, 0.1f);
    glide(c_.roll, t.roll, 0.08f);
    glide(c_.grass, t.grass, 0.15f);
    glide(c_.buffet, t.buffet, 0.08f);
    glide(c_.external, t.external, 0.06f);
    glide(c_.pan, t.pan, 0.04f);
    glide(c_.headYaw, c_.headYaw + static_cast<float>(wrapPi(static_cast<double>(t.headYaw - c_.headYaw))), 0.04f);
    glide(c_.master, t.master, 0.03f);

    if (p_.touchdownCount != touchdowns_) {
        touchdowns_ = p_.touchdownCount;
        thumpKick_ = fin(p_.touchdownSink / 2.5, 0.15, 1.0);
        thumpPhase_ = 0.0f;
    }

    // Exhaust pulse shape: shorter (brighter) with load, never longer than a fraction of the firing period.
    const float period = 1.0f / std::fmax(c_.firing, 15.0f);
    const float tau = clampf(period * (0.2f - 0.13f * c_.load), 0.00025f, 0.008f);
    dec1_ = std::exp(-1.0f / (tau * fs_));
    dec2_ = std::exp(-1.0f / (0.22f * tau * fs_));
    const EngineSoundConfig& e = cfg_.engine;
    const float cutoff = e.baseCutoffHz + e.loadCutoffHz * c_.load * std::sqrt(c_.load) + c_.firing;
    silencer1_.cutoff(cutoff, fs_);
    silencer2_.cutoff(1.8f * cutoff, fs_);
    const float facingBack = 0.5f - 0.5f * std::cos(c_.headYaw);  // head shadow lifts when looking at the engine
    occlusion_.cutoff((1.0f - c_.external) * (5000.0f + 9000.0f * facingBack) + c_.external * 14000.0f, fs_);
    whistle_.set(clampf(0.2f * c_.tas / 0.003f, 200.0f, 6000.0f), 28.0f, fs_);  // Strouhal 0.2, 3 mm wire
}

void SoundSynth::synthesize(float* l, float* r) {
    control();
    const Gains to = gainsFor(c_);
    Gains g = g_, d;
    constexpr float kInv = 1.0f / kBlock;
#define TRIKE_GAINS(X)                                                                                      \
    X(engine) X(comb) X(intake) X(direct) X(mech) X(starter) X(propTone) X(propNoise) X(propMix) X(wind) \
    X(whistle) X(tyre) X(buffet) X(mixEngine) X(mixProp) X(mixWind) X(mixGround) X(left) X(right) X(master)
#define TRIKE_DELTA(f) d.f = (to.f - g.f) * kInv;
#define TRIKE_STEP(f) g.f += d.f;
    TRIKE_GAINS(TRIKE_DELTA)

    const EngineSoundConfig& e = cfg_.engine;
    const float fireInc = c_.firing / fs_;
    const float crankInc = 0.5f * fireInc;  // two firings per crank turn on both engines
    const float gearInc = std::fmin(crankInc * e.gearTeeth, 0.45f);
    const float irregular = clampf(c_.rough + e.lightLoadRoughness * (1.0f - c_.load), 0.0f, 1.0f);
    const float propInc = c_.bpf / fs_;
    const float gust = gust_.lp(nGust_.next());
    const float gustGain = clampf(1.0f + 0.3f * gust * gust_.noiseNorm(), 0.3f, 2.0f);
    const float bodyNorm = 0.8f * windBody_[0].noiseNorm(), lowNorm = 0.55f * windLow_[0].noiseNorm();
    const float hissNorm = 0.25f * windHiss_[0].noiseNorm();
    const float whistleNorm = 1.0f / std::sqrt(std::fmax(whistle_.g / whistle_.k, 1e-3f));
    const float bumpRate = c_.roll * (0.5f + 2.0f * c_.grass) / fs_;
    const float thumpInc = 55.0f / fs_, thumpDecay = std::exp(-1.0f / (0.11f * fs_));
    const float thumpRise = 1.0f - std::exp(-1.0f / (0.004f * fs_));

    for (int i = 0; i < kBlock; ++i) {
        TRIKE_GAINS(TRIKE_STEP)

        // --- engine: one pressure pulse per firing, shaped by header pipe, resonances and silencer ---
        firePhase_ += fireInc;
        if (firePhase_ >= fireAt_ && fireInc > 0.0f) {
            const float frac = clampf((firePhase_ - fireAt_) / fireInc, 0.0f, 1.0f);  // sub-sample onset
            const float a = cylAmp_[cyl_] * (1.0f + irregular * 0.7f * nEvent_.next());
            env1_ += a * (1.0f - frac * (1.0f - dec1_));
            env2_ += a * (1.0f - frac * (1.0f - dec2_));
            firePhase_ -= 1.0f;
            cyl_ = (cyl_ + 1) % e.cylinders;
            fireAt_ = 1.0f + cylOffset_[cyl_] + 0.04f * irregular * nEvent_.next();
        }
        env1_ *= dec1_;
        env2_ *= dec2_;
        const float pulse = env1_ - env2_;
        const float noise = nEngine_.next();
        float x = pulse * (1.6f + g.comb * noise);
        const int rd = (delayPos_ - delayLen_ + kDelay) % kDelay;
        x += e.pipeReflection * delay_[rd];
        delay_[delayPos_] = x;
        delayPos_ = (delayPos_ + 1) % kDelay;
        x -= radiation_.lp(x);  // the open end radiates the changing flow, not the mean
        const float body = silencer2_.lp(silencer1_.lp(x));
        float eng = body + e.res1Gain * res1_.process(x) + e.res2Gain * res2_.process(x) + g.direct * x;
        eng *= g.engine;
        // intake roar pulsing with the induction strokes, gear mesh and starter
        crankPhase_ = wrap01(crankPhase_ + crankInc);
        eng += g.intake * intake_.process(noise * (0.6f + 0.4f * sine(wrap01(firePhase_))));
        gearPhase_ = wrap01(gearPhase_ + gearInc);
        eng += g.mech * sine(gearPhase_) * (1.0f + 0.5f * sine(crankPhase_));
        starterPhase_ = wrap01(starterPhase_ + (520.0f + 140.0f * sine(wrap01(firePhase_))) / fs_);
        eng += g.starter * (sine(starterPhase_) + 0.4f * sine(wrap01(3.0f * starterPhase_)));
        eng = occlusion_.lp(eng);

        // --- propeller ---
        propPhase_ = wrap01(propPhase_ + propInc);
        const float pp = propPhase_ * kTable;
        const int k = static_cast<int>(pp);
        const float kf = pp - static_cast<float>(k);
        const float lo = propLow_[k] + (propLow_[k + 1] - propLow_[k]) * kf;
        const float hi = propHigh_[k] + (propHigh_[k + 1] - propHigh_[k]) * kf;
        const float prop = g.propTone * (lo + (hi - lo) * g.propMix) +
                           g.propNoise * propBand_.process(nProp_.next()) * 3.0f * (0.7f + 0.3f * sine(propPhase_));

        // --- wind (independent per ear), wire whistle, stall buffet ---
        float w[2];
        float white = 0.0f;
        for (int ch = 0; ch < 2; ++ch) {
            white = nWind_[ch].next();
            w[ch] = bodyNorm * windBody_[ch].lp(white) + lowNorm * gustGain * windLow_[ch].lp(white) +
                    hissNorm * windHiss_[ch].lp(white);
            w[ch] *= 1.732f;  // uniform noise has variance 1/3
        }
        const float whistle = g.whistle * whistleNorm * whistle_.process(white) * gustGain;
        const float shake = buffetMod_.lp(nGround_.next()) * 18.0f;
        const float buffet = g.buffet * buffetLp_.lp(nGround_.next()) * 8.0f * (0.4f + std::fmin(std::fabs(shake), 1.5f));

        // --- tyres and touchdown ---
        const float grit = nGround_.next();
        float ground = g.tyre * tyre_.lp(grit) * 6.0f;
        float hit = 0.0f;
        if (bumpRate > 0.0f && 0.5f * (nGround_.next() + 1.0f) < bumpRate * 3.0f) hit = nGround_.next() * 25.0f;
        ground += g.tyre * bump_.process(hit);
        thumpEnv_ *= thumpDecay;
        thumpKick_ *= 1.0f - thumpRise;  // the impact energy moves into the envelope over a few milliseconds
        thumpEnv_ += thumpKick_ * thumpRise;
        thumpPhase_ = wrap01(thumpPhase_ + thumpInc);
        ground += 0.45f * thumpEnv_ * (sine(thumpPhase_) + 2.0f * thumpNoise_.lp(grit));

        const float src = g.mixEngine * eng + g.mixProp * prop + g.mixGround * ground;
        const float wg = g.mixWind * g.wind, wh = g.mixWind * (g.wind * whistle + buffet);
        const float bus[2] = {g.left * src + wg * w[0] + wh, g.right * src + wg * w[1] + wh};
        float y[2];
        for (int ch = 0; ch < 2; ++ch) {  // dc blocker, then master
            dcY_[ch] = bus[ch] - dcX_[ch] + dcR_ * dcY_[ch];
            dcX_[ch] = bus[ch];
            y[ch] = g.master * dcY_[ch];
        }
        l[i] = y[0];
        r[i] = y[1];
    }
#undef TRIKE_STEP
#undef TRIKE_DELTA
#undef TRIKE_GAINS
    g_ = to;
}

// Look-ahead peak limiter: the gain ramp over the pending block ends low enough for the block after it too.
void SoundSynth::nextBlock() {
    float l[kBlock], r[kBlock];
    synthesize(l, r);
    float peak = 0.0f;
    for (int i = 0; i < kBlock; ++i) peak = std::fmax(peak, std::fmax(std::fabs(l[i]), std::fabs(r[i])));
    const float release = limGain_ + (1.0f - limGain_) * limRelease_;
    float target = std::fmin(release > 0.99999f ? 1.0f : release,
                             std::fmin(limiterTarget(pendPeak_), limiterTarget(peak)));
    const float step = (target - limGain_) * (1.0f / kBlock);
    const float ceil = cfg_.ceiling;
    for (int i = 0; i < kBlock; ++i) {
        const float gain = limGain_ + step * static_cast<float>(i + 1);
        outL_[i] = clampf(pendL_[i] * gain, -ceil, ceil);
        outR_[i] = clampf(pendR_[i] * gain, -ceil, ceil);
        pendL_[i] = l[i];
        pendR_[i] = r[i];
    }
    limGain_ = target;
    pendPeak_ = peak;
}

void SoundSynth::render(float* out, int frames, int channels) {
    if (!out || frames <= 0 || channels <= 0) return;
    const FlushToZero ftz;
    for (int done = 0; done < frames;) {
        if (pos_ == kBlock) {
            nextBlock();
            pos_ = 0;
        }
        const int n = frames - done < kBlock - pos_ ? frames - done : kBlock - pos_;
        for (int i = 0; i < n; ++i, ++pos_) {
            float* f = out + static_cast<std::ptrdiff_t>(done + i) * channels;
            if (channels == 1) {
                f[0] = 0.5f * (outL_[pos_] + outR_[pos_]);
                continue;
            }
            f[0] = outL_[pos_];
            f[1] = outR_[pos_];
            for (int c = 2; c < channels; ++c) f[c] = 0.0f;
        }
        done += n;
    }
}

}  // namespace trike::audio
