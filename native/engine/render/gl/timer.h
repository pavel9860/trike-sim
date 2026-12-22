// Per-pass timing: EXT_disjoint_timer_query results, read back a few frames later without stalling; CPU wall time
// when the extension is missing. TIME_ELAPSED queries cannot nest: one begin()/end() pair at a time per context.
#pragma once
#include <chrono>

#include "render/gl/caps.h"

namespace trike::gl {

class PassTimer {
public:
    static constexpr int kMaxSlots = 8;
    static constexpr int kLatency = 4;  // frames in flight

    void init(const Caps& caps);
    void shutdown();
    void beginFrame();
    void begin(int slot);
    void end();
    void endFrame();
    void flushBlocking();  // glFinish and collect everything (tests, benchmarks)
    double ms(int slot) const { return ms_[slot]; }
    double frameMs() const;
    bool gpu() const { return gpu_; }

private:
    void collect(bool wait);
    struct Frame {
        GLuint query[kMaxSlots] = {};
        double cpuMs[kMaxSlots] = {};
        unsigned used = 0;
        bool pending = false;
    };
    Frame frames_[kLatency];
    double ms_[kMaxSlots] = {};
    std::chrono::steady_clock::time_point t0_;
    uint32_t gen_ = 0;
    int cur_ = 0, active_ = -1;
    bool gpu_ = false, inFrame_ = false;
};

}  // namespace trike::gl
