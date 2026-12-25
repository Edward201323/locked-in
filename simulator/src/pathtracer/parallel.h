#pragma once

#include <algorithm>
#include <atomic>
#include <thread>
#include <vector>

namespace pathtracer {

// As many threads as asked for, or one for each processor if that is 0.
inline int threadsFor(int asked) {
    return asked > 0 ? asked : std::max(1, static_cast<int>(std::thread::hardware_concurrency()));
}

// Runs work(0) to work(count - 1), each on whichever thread is free next, and waits for all of them.
template <class Work>
void inParallel(int count, int threads, Work work) {
    std::atomic<int> next{0};
    auto run = [&] {
        for (int i; (i = next++) < count;) work(i);
    };
    std::vector<std::thread> others;
    for (int i = 1; i < std::min(threadsFor(threads), count); ++i) others.emplace_back(run);
    run();
    for (std::thread& other : others) other.join();
}

}
