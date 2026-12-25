#pragma once

#include <algorithm>
#include <atomic>
#include <thread>
#include <vector>

#include <pthread/qos.h>

namespace pathtracer {

// As many threads as asked for, or one for each processor if that is 0.
inline int threadsFor(int asked) {
    return asked > 0 ? asked : std::max(1, static_cast<int>(std::thread::hardware_concurrency()));
}

// Runs work(0) to work(count - 1), each on whichever thread is free next, and waits for all of them. The threads are as urgent as
// the one that calls this.
template <class Work>
void inParallel(int count, int threads, Work work) {
    std::atomic<int> next{0};
    auto run = [&] {
        for (int i; (i = next++) < count;) work(i);
    };
    std::vector<std::thread> others;
    const qos_class_t urgency = qos_class_self();
    for (int i = 1; i < std::min(threadsFor(threads), count); ++i) {
        others.emplace_back([&] {
            if (urgency != QOS_CLASS_UNSPECIFIED) pthread_set_qos_class_self_np(urgency, 0);
            run();
        });
    }
    run();
    for (std::thread& other : others) other.join();
}

}
