// Wait-free single-producer single-consumer hand-off of the newest value (triple buffering).
#pragma once
#include <atomic>

namespace trike::audio {

template <typename T>
class TripleBuffer {
public:
    // Producer thread only.
    void write(const T& v) {
        slot_[back_] = v;
        back_ = middle_.exchange(back_ | kFresh, std::memory_order_acq_rel) & kIndex;
    }
    // Consumer thread only. Returns false, leaving `out` untouched, when nothing new was written.
    bool read(T& out) {
        if (!(middle_.load(std::memory_order_relaxed) & kFresh)) return false;
        front_ = middle_.exchange(front_, std::memory_order_acq_rel) & kIndex;
        out = slot_[front_];
        return true;
    }

private:
    static constexpr unsigned kIndex = 3u, kFresh = 4u;
    T slot_[3]{};
    std::atomic<unsigned> middle_{1u};
    unsigned back_{0u}, front_{2u};
};

}  // namespace trike::audio
