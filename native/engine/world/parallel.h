// Static row partitioning over std::thread. Each row is computed independently, so results do not depend on the
// thread count.
#pragma once
#include <thread>
#include <vector>

namespace trike {

template <class F>
void parallelRows(int threads, int rows, const F& f) {
    if (threads <= 1 || rows < 2 * threads) {
        for (int r = 0; r < rows; ++r) f(r);
        return;
    }
    std::vector<std::thread> pool;
    // Interleaved rows balance uneven work (sea rows are cheap).
    auto work = [&](int t) {
        for (int r = t; r < rows; r += threads) f(r);
    };
    for (int t = 1; t < threads; ++t) pool.emplace_back(work, t);
    work(0);
    for (std::thread& th : pool) th.join();
}

}  // namespace trike
