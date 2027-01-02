#include "enlarging_at_work.h"

#include <fcntl.h>
#include <pthread.h>
#include <unistd.h>

#include <atomic>
#include <cerrno>
#include <chrono>
#include <csignal>
#include <mutex>
#include <thread>

namespace pathtracer {

namespace {

const std::chrono::seconds kLongestHoldUp(1);

std::atomic<bool> isEnding{false};
int signalsIn = -1, signalsOut = -1;
const pthread_t mainThread = pthread_self();

std::shared_timed_mutex& atWork() {
    static std::shared_timed_mutex& mutex = *new std::shared_timed_mutex;
    return mutex;
}

[[noreturn]] void waitForTheEnd() {
    for (;;) pause();
}

void stopMainThreadAndPassOn(int signal) {
    const int errorBefore = errno;
    if (pthread_main_np()) {
        const char number = static_cast<char>(signal);
        (void)!write(signalsIn, &number, 1);
        waitForTheEnd();
    }
    pthread_kill(mainThread, signal);
    errno = errorBefore;
}

void endWhenNothingIsAtWork() {
    char signal = 0;
    while (read(signalsOut, &signal, 1) != 1) {}
    isEnding = true;
    (void)atWork().try_lock_for(kLongestHoldUp);
    std::signal(signal, SIG_DFL);
    kill(getpid(), signal);
    waitForTheEnd();
}

void handOver(int signal) {
    struct sigaction action;
    if (sigaction(signal, nullptr, &action) != 0 || action.sa_handler != SIG_DFL) return;
    action.sa_handler = stopMainThreadAndPassOn;
    action.sa_flags = SA_RESTART;
    sigaction(signal, &action, nullptr);
}

}

void EnlargingAtWork::holdUpEndingSignals() {
    static std::once_flag once;
    std::call_once(once, [] {
        int ends[2];
        if (pipe(ends) != 0) return;
        for (const int end : ends) fcntl(end, F_SETFD, FD_CLOEXEC);
        signalsOut = ends[0];
        signalsIn = ends[1];
        std::thread(endWhenNothingIsAtWork).detach();
        for (const int signal : {SIGTERM, SIGINT, SIGHUP}) handOver(signal);
    });
}

EnlargingAtWork::EnlargingAtWork() {
    if (isEnding) waitForTheEnd();
    lock_ = std::shared_lock(atWork());
}

}
