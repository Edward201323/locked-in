#pragma once

#include <algorithm>
#include <atomic>
#include <thread>
#include <vector>

#include <pthread/qos.h>

namespace pathtracer {

inline int threadCount(int requested) {
    if (requested > 0) return requested;
    return std::max(1, static_cast<int>(std::thread::hardware_concurrency()));
}

template <class Work>
void inParallel(int count, int threads, Work work) {
    std::atomic<int> next{0};
    const auto runRemaining = [&] {
        for (int i = next++; i < count; i = next++) work(i);
    };
    std::vector<std::thread> helpers;
    const qos_class_t callersPriority = qos_class_self();
    for (int i = 1; i < std::min(threadCount(threads), count); ++i) {
        helpers.emplace_back([&] {
            if (callersPriority != QOS_CLASS_UNSPECIFIED) pthread_set_qos_class_self_np(callersPriority, 0);
            runRemaining();
        });
    }
    runRemaining();
    for (std::thread& helper : helpers) helper.join();
}

}
