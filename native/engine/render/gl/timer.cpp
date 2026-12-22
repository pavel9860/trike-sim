#include "render/gl/timer.h"

namespace trike::gl {

void PassTimer::init(const Caps& caps) {
    shutdown();
    gpu_ = caps.timerQuery;
    gen_ = contextGeneration();
    if (gpu_)
        for (Frame& f : frames_) glGenQueries(kMaxSlots, f.query);
}

void PassTimer::shutdown() {
    if (gpu_ && gen_ == contextGeneration())
        for (Frame& f : frames_) glDeleteQueries(kMaxSlots, f.query);
    for (Frame& f : frames_) f = Frame{};
    for (double& m : ms_) m = 0.0;
    gpu_ = inFrame_ = false;
    active_ = -1;
    cur_ = 0;
}

void PassTimer::beginFrame() {
    collect(false);
    Frame& f = frames_[cur_];
    // Still pending after kLatency frames: drop it rather than stall.
    f.pending = false;
    f.used = 0;
    inFrame_ = true;
}

void PassTimer::begin(int slot) {
    if (!inFrame_ || active_ >= 0 || slot < 0 || slot >= kMaxSlots) return;
    Frame& f = frames_[cur_];
    if (f.used & (1u << slot)) return;  // one interval per slot and frame
    active_ = slot;
    if (gpu_)
        glBeginQuery(GL_TIME_ELAPSED_EXT, f.query[slot]);
    else
        t0_ = std::chrono::steady_clock::now();
}

void PassTimer::end() {
    if (active_ < 0) return;
    Frame& f = frames_[cur_];
    if (gpu_)
        glEndQuery(GL_TIME_ELAPSED_EXT);
    else
        f.cpuMs[active_] = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0_).count();
    f.used |= 1u << active_;
    active_ = -1;
}

void PassTimer::endFrame() {
    end();
    if (!inFrame_) return;
    frames_[cur_].pending = true;
    cur_ = (cur_ + 1) % kLatency;
    inFrame_ = false;
}

void PassTimer::collect(bool wait) {
    // Oldest first, so the newest finished frame wins.
    for (int i = 0; i < kLatency; ++i) {
        Frame& f = frames_[(cur_ + i) % kLatency];
        if (!f.pending) continue;
        double v[kMaxSlots] = {};
        bool ready = true;
        for (int s = 0; s < kMaxSlots && ready; ++s) {
            if (!(f.used & (1u << s))) continue;
            if (!gpu_) {
                v[s] = f.cpuMs[s];
                continue;
            }
            GLuint avail = 0;
            if (!wait) glGetQueryObjectuiv(f.query[s], GL_QUERY_RESULT_AVAILABLE, &avail);
            if (!wait && !avail) {
                ready = false;
            } else {
                GLuint ns = 0;
                glGetQueryObjectuiv(f.query[s], GL_QUERY_RESULT, &ns);
                v[s] = static_cast<double>(ns) * 1e-6;
            }
        }
        if (!ready) break;
        f.pending = false;
        GLint disjoint = 0;
        if (gpu_) glGetIntegerv(GL_GPU_DISJOINT_EXT, &disjoint);  // clock changed: results are meaningless
        if (!disjoint)
            for (int s = 0; s < kMaxSlots; ++s) ms_[s] = v[s];
    }
}

void PassTimer::flushBlocking() {
    glFinish();
    collect(true);
}

double PassTimer::frameMs() const {
    double s = 0.0;
    for (double m : ms_) s += m;
    return s;
}

}  // namespace trike::gl
