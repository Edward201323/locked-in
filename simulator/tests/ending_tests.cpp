#include "ending_tests.h"

#include <mach-o/dyld.h>
#include <spawn.h>
#include <sys/wait.h>
#include <unistd.h>

#include <chrono>
#include <csignal>
#include <cstdlib>
#include <optional>
#include <random>
#include <string>
#include <thread>

#include "pathtracer/enlarging_at_work.h"
#include "pathtracer/metal_exposure.h"
#include "pathtracer/metal_preview.h"
#include "pathtracer_testing.h"

extern char** environ;

namespace {

const int kWidth = 1280, kHeight = 800;
const double kMsForSmallPictures = 3;

void pause(double seconds) { std::this_thread::sleep_for(std::chrono::duration<double>(seconds)); }

std::string thisProgram() {
    char path[4096];
    uint32_t size = sizeof path;
    return _NSGetExecutablePath(path, &size) == 0 ? path : "";
}

const int kEndingSignals[] = {SIGTERM, SIGINT, SIGHUP};
const double kNever = 15;

class Program {
public:
    explicit Program(std::string task) {
        int ends[2];
        if (pipe(ends) != 0) return;
        said_ = ends[0];
        posix_spawn_file_actions_t actions;
        posix_spawn_file_actions_init(&actions);
        posix_spawn_file_actions_adddup2(&actions, ends[1], STDOUT_FILENO);
        posix_spawn_file_actions_addclose(&actions, ends[0]);
        posix_spawn_file_actions_addclose(&actions, ends[1]);
        sigset_t ending;
        sigemptyset(&ending);
        for (const int signal : kEndingSignals) sigaddset(&ending, signal);
        posix_spawnattr_t attributes;
        posix_spawnattr_init(&attributes);
        posix_spawnattr_setsigdefault(&attributes, &ending);
        posix_spawnattr_setflags(&attributes, POSIX_SPAWN_SETSIGDEF);
        std::string path = thisProgram();
        char* const arguments[] = {path.data(), task.data(), nullptr};
        if (posix_spawn(&id_, path.c_str(), &actions, &attributes, arguments, environ) != 0) id_ = -1;
        posix_spawnattr_destroy(&attributes);
        posix_spawn_file_actions_destroy(&actions);
        close(ends[1]);
    }
    ~Program() {
        if (id_ > 0) {
            kill(id_, SIGKILL);
            waitpid(id_, nullptr, 0);
        }
        if (said_ >= 0) close(said_);
    }
    Program(const Program&) = delete;
    Program& operator=(const Program&) = delete;

    bool isRunning() const { return id_ > 0; }
    std::optional<double> nextTime() {
        double time = 0;
        if (read(said_, &time, sizeof time) != sizeof time) return std::nullopt;
        return time;
    }
    double secondsToEndAfter(int signal) {
        if (!isRunning()) return kNever;
        const double sent = seconds();
        kill(id_, signal);
        int status = 0;
        while (waitpid(id_, &status, WNOHANG) != id_) {
            if (seconds() > sent + kNever) return kNever;
            pause(0.001);
        }
        id_ = -1;
        endedBy_ = WIFSIGNALED(status) ? WTERMSIG(status) : 0;
        return seconds() - sent;
    }
    int endedBy() const { return endedBy_; }

private:
    pid_t id_ = -1;
    int said_ = -1, endedBy_ = 0;
};

bool sayTime() {
    const double now = seconds();
    return write(STDOUT_FILENO, &now, sizeof now) == sizeof now;
}

void enlargePictures() {
    const double kPatienceSeconds = 30;
    const auto world = std::make_shared<World>();
    lightRoomEvenly(*world, 0.5f);
    world->finish();
    MetalPreview preview;
    const auto render = [&](double radians, PreviewKind kind) {
        const View view = viewOf({0.9 * std::sin(radians), -0.9 * std::cos(radians), 0.45}, {0, 0, 0.09}, 0.6, kWidth, kHeight);
        return preview.render(world, view, fewThreads(), kMsForSmallPictures, kind, nullptr) && preview.width() == kWidth;
    };
    const double started = seconds();
    while (!render(0, PreviewKind::StandingStill)) {
        if (seconds() > started + kPatienceSeconds) std::exit(1);
        pause(0.02);
    }
    sayTime();
    for (int i = 1; render(0.004 * i, PreviewKind::WhileMoving); ++i) {}
    std::exit(1);
}

}

int enlargePicturesUntilEnded() {
    std::thread(enlargePictures).join();
    return 1;
}

int sayTimesWhileChipNeverFinishes() {
    EnlargingAtWork::holdUpEndingSignals();
    std::thread([] {
        const EnlargingAtWork enlarging;
        pause(kNever);
    }).detach();
    pause(0.1);
    while (sayTime()) pause(0.005);
    return 1;
}

void testEnding() {
    test("ending: once it is told to end, a program does nothing more, and it ends even if the graphics chip never finishes", [] {
        const double kAtOnceSeconds = 0.3, kLongestSeconds = 2;
        for (const int signal : kEndingSignals) {
            Program program("--say-times-while-chip-never-finishes");
            const bool hasBegun = program.isRunning() && program.nextTime().has_value();
            CHECK(hasBegun);
            if (!hasBegun) return;
            const double told = seconds();
            const double took = program.secondsToEndAfter(signal);
            CHECK_MSG(took < kLongestSeconds, "it took " + number(took) + " s");
            CHECK_MSG(program.endedBy() == signal, "signal " + number(signal) + " ended it as " + number(program.endedBy()));
            if (program.isRunning()) return;
            double last = told;
            while (const std::optional<double> time = program.nextTime()) last = *time;
            CHECK_MSG(last < told + kAtOnceSeconds, "it went on for " + number(last - told) + " s");
        }
    });
    if (!MetalExposure::available()) return;
    test("ending: a program that another one ends while it enlarges pictures is gone at once", [] {
        const int kTries = 100;
        const double kAtOnceSeconds = 1, kLongestHeadStart = 0.05;
        std::mt19937 random(1);
        std::uniform_real_distribution<double> headStart(0, kLongestHeadStart);
        int late = 0;
        for (int i = 0; i < kTries; ++i) {
            const int signal = kEndingSignals[i % 3];
            Program program("--enlarge-until-ended");
            const bool isEnlarging = program.isRunning() && program.nextTime().has_value();
            CHECK_MSG(isEnlarging, "it never enlarged a picture");
            if (!isEnlarging) return;
            pause(headStart(random));
            late += program.secondsToEndAfter(signal) > kAtOnceSeconds;
            CHECK_MSG(program.endedBy() == signal, "signal " + number(signal) + " ended it as " + number(program.endedBy()));
        }
        CHECK_MSG(late == 0, number(late) + " of " + number(kTries) + " took more than a second");
    });
}
