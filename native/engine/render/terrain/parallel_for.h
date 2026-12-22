// Work sharing for start-up generation. Every index writes its own slice of the output, so the result does not
// depend on the number of threads or on the order in which they finish.
#pragma once
#include <algorithm>
#include <atomic>
#include <thread>
#include <vector>

namespace trike::render::land {

template <class F>
void parallelFor(int count, const F& f) {
    const int threads = std::min(count, int(std::clamp(std::thread::hardware_concurrency(), 1u, 8u)));
    std::atomic<int> next{0};
    const auto work = [&] {
        for (int i = next.fetch_add(1, std::memory_order_relaxed); i < count; i = next.fetch_add(1, std::memory_order_relaxed))
            f(i);
    };
    std::vector<std::thread> pool;
    pool.reserve(size_t(std::max(threads - 1, 0)));
    for (int t = 1; t < threads; ++t) pool.emplace_back(work);
    work();
    for (std::thread& th : pool) th.join();
}

}  // namespace trike::render::land
