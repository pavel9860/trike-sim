// Fully synthesised aircraft sound: Rotax exhaust/intake/mechanics, geared three-blade propeller, wind, wire
// whistle, tyres, touchdown and stall buffet. setParams() may be called from one other thread while render()
// runs on the audio thread; render() never allocates, locks or blocks.
#pragma once
#include <cstdint>

#include "audio/dsp.h"
#include "audio/triple_buffer.h"

namespace trike::audio {

// Frequencies [Hz]; zero for non-positive arguments.
double firingFrequencyHz(double rpm, int cylinders, int strokes);
double bladePassFrequencyHz(double propRpm, int blades);

struct EngineSoundConfig {
    int cylinders{4};
    int strokes{4};
    // Voicing values below are tuned by ear-oriented intent, not measured from the engines [low].
    float pipeDelayMs{4.4f};      // exhaust header round trip
    float pipeReflection{-0.35f};
    float res1Hz{110.0f}, res1Q{1.6f}, res1Gain{0.9f};  // muffler body
    float res2Hz{390.0f}, res2Q{3.0f}, res2Gain{0.55f};
    float baseCutoffHz{380.0f}, loadCutoffHz{3200.0f};  // silencer low-pass, opens with load
    float lightLoadRoughness{0.0f};                     // two-stroke "four-stroking" at part throttle
    float gearTeeth{21.0f};                             // reduction gear mesh order (of crank speed)

    static EngineSoundConfig rotax912() { return {}; }  // four-stroke flat four
    static EngineSoundConfig rotax582() {               // two-stroke twin with tuned exhaust
        return {2, 2, 3.1f, -0.5f, 210.0f, 2.2f, 0.8f, 920.0f, 4.5f, 0.7f, 620.0f, 4200.0f, 0.25f, 23.0f};
    }
};

struct MixGains {
    float engine{1.0f}, prop{1.0f}, wind{1.0f}, ground{1.0f};
};

struct AudioConfig {
    EngineSoundConfig engine{};
    MixGains cockpit{0.9f, 0.9f, 1.0f, 1.0f};
    MixGains external{1.0f, 1.0f, 0.25f, 0.6f};
    int sampleRate{48000};
    uint64_t seed{1};
    float ceiling{0.9f};       // no output sample exceeds this
    float windExponent{5.5f};  // radiated wind noise power ~ V^n (dipole to quadrupole, Lighthill/Curle) [low]
};

struct SoundParams {
    bool engineRunning{false};  // combustion
    bool cranking{false};       // starter engaged
    double firingHz{0.0};       // also while cranking or windmilling: compression thumps
    double load{0.0};           // [0, 1]
    double roughness{0.0};      // [0, 1]
    double propRpm{0.0};
    double bladePassHz{0.0};
    double tas{0.0};  // [m/s]
    bool onGround{false};
    double groundSpeed{0.0};       // [m/s]
    double surfaceRoughness{0.0};  // [0, 1]
    double stallBuffet{0.0};       // [0, 1]
    uint32_t touchdownCount{0};    // increment on every touchdown ...
    double touchdownSink{0.0};     // ... with its sink rate [m/s]
    double cameraExternal{0.0};    // 0 cockpit .. 1 external view
    double pan{0.0};               // external view: aircraft direction, -1 left .. 1 right
    double headYaw{0.0};           // cockpit view: head turn [rad], right positive
    double masterGain{0.8};
};

class SoundSynth {
public:
    SoundSynth() : SoundSynth(AudioConfig{}) {}
    explicit SoundSynth(const AudioConfig& cfg);

    void setParams(const SoundParams& p) { mailbox_.write(p); }
    // Interleaved float output; channels beyond the second are silent, one channel gets the downmix.
    void render(float* out, int frames, int channels);
    void setSampleRate(int hz);  // audio thread (or before it starts) only
    int sampleRate() const { return static_cast<int>(fs_); }
    float limiterGain() const { return limGain_; }

private:
    static constexpr int kBlock = 32;  // control rate 1.5 kHz; also the limiter look-ahead
    static constexpr int kMaxCyl = 4;
    static constexpr int kTable = 1024;
    static constexpr int kDelay = 1024;

    // Smoothed control values.
    struct Ctl {
        float firing{0}, load{0}, rough{0}, run{0}, crank{0}, propRpm{0}, bpf{0}, tas{0}, roll{0}, grass{0}, buffet{0},
            external{0}, pan{0}, headYaw{0}, master{0};
    };
    // Per-sample gains, ramped linearly across a block.
    struct Gains {
        float engine{0}, comb{0}, intake{0}, direct{0}, mech{0}, starter{0}, propTone{0}, propNoise{0}, propMix{0}, wind{0},
            whistle{0}, tyre{0}, buffet{0}, mixEngine{0}, mixProp{0}, mixWind{0}, mixGround{0}, left{1}, right{1},
            master{0};
    };

    void control();
    Gains gainsFor(const Ctl& c) const;
    void synthesize(float* l, float* r);
    void nextBlock();
    float sine(float phase) const;
    float limiterTarget(float peak) const;

    AudioConfig cfg_;
    TripleBuffer<SoundParams> mailbox_;
    SoundParams p_{};
    Ctl c_{};
    Gains g_{};
    bool started_{false};
    float fs_{48000.0f};

    // engine
    dsp::Noise nEvent_, nEngine_;
    float cylAmp_[kMaxCyl]{}, cylOffset_[kMaxCyl]{};
    float firePhase_{0}, fireAt_{1}, crankPhase_{0}, gearPhase_{0}, starterPhase_{0};
    int cyl_{0};
    float env1_{0}, env2_{0}, dec1_{0}, dec2_{0};
    float delay_[kDelay]{};
    int delayPos_{0}, delayLen_{200};
    dsp::BandPass res1_, res2_, intake_;
    dsp::OnePole silencer1_, silencer2_, radiation_, occlusion_;
    // propeller, wind, ground
    float sine_[kTable + 1]{}, propLow_[kTable + 1]{}, propHigh_[kTable + 1]{};
    float propPhase_{0};
    dsp::Noise nProp_, nWind_[2], nGust_, nGround_;
    dsp::BandPass propBand_, whistle_, bump_;
    dsp::OnePole windBody_[2], windHiss_[2], windLow_[2], gust_, tyre_, thumpNoise_, buffetLp_, buffetMod_;
    float thumpEnv_{0}, thumpPhase_{0}, thumpKick_{0};
    uint32_t touchdowns_{0};
    // output
    float dcX_[2]{}, dcY_[2]{}, dcR_{0.998f};
    float pendL_[kBlock]{}, pendR_[kBlock]{}, outL_[kBlock]{}, outR_[kBlock]{};
    float pendPeak_{0}, limGain_{1.0f}, limRelease_{0.01f};
    int pos_{kBlock};
};

}  // namespace trike::audio
