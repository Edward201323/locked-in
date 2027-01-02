#include "ending_tests.h"

#include <mach-o/dyld.h>
#include <spawn.h>
#include <sys/wait.h>
#include <unistd.h>

#include <algorithm>
#include <chrono>
#include <csignal>
#include <random>
#include <string>
#include <thread>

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

class EnlargingProgram {
public:
    EnlargingProgram() {
        int ends[2];
        if (pipe(ends) != 0) return;
        posix_spawn_file_actions_t actions;
        posix_spawn_file_actions_init(&actions);
        posix_spawn_file_actions_adddup2(&actions, ends[1], STDOUT_FILENO);
        posix_spawn_file_actions_addclose(&actions, ends[0]);
        posix_spawn_file_actions_addclose(&actions, ends[1]);
        std::string path = thisProgram(), task = "--enlarge-until-ended";
        char* const arguments[] = {path.data(), task.data(), nullptr};
        if (posix_spawn(&id_, path.c_str(), &actions, nullptr, arguments, environ) != 0) id_ = -1;
        posix_spawn_file_actions_destroy(&actions);
        close(ends[1]);
        char said = 0;
        isEnlarging_ = id_ > 0 && read(ends[0], &said, 1) == 1;
        close(ends[0]);
    }
    ~EnlargingProgram() {
        if (id_ <= 0) return;
        kill(id_, SIGKILL);
        waitpid(id_, nullptr, 0);
    }
    EnlargingProgram(const EnlargingProgram&) = delete;
    EnlargingProgram& operator=(const EnlargingProgram&) = delete;

    bool isEnlarging() const { return isEnlarging_; }
    double secondsToEndAfter(int signal, int& endedBy) {
        const double sent = seconds();
        kill(id_, signal);
        int status = 0;
        waitpid(id_, &status, 0);
        id_ = -1;
        endedBy = WIFSIGNALED(status) ? WTERMSIG(status) : 0;
        return seconds() - sent;
    }

private:
    pid_t id_ = -1;
    bool isEnlarging_ = false;
};

}

int enlargePicturesUntilEnded() {
    const double kPatienceSeconds = 30;
    const auto world = std::make_shared<World>();
    lightRoomEvenly(*world, 0.5f);
    world->finish();
    const auto render = [&, preview = std::make_shared<MetalPreview>()](double radians, PreviewKind kind) {
        const View view = viewOf({0.9 * std::sin(radians), -0.9 * std::cos(radians), 0.45}, {0, 0, 0.09}, 0.6, kWidth, kHeight);
        return preview->render(world, view, fewThreads(), kMsForSmallPictures, kind, nullptr) && preview->width() == kWidth;
    };
    const double started = seconds();
    while (!render(0, PreviewKind::StandingStill)) {
        if (seconds() > started + kPatienceSeconds) return 1;
        pause(0.02);
    }
    if (write(STDOUT_FILENO, "e", 1) != 1) return 1;
    for (int i = 1; render(0.004 * i, PreviewKind::WhileMoving); ++i) {}
    return 1;
}

void testEnding() {
    if (!MetalExposure::available()) return;
    test("ending: a program that another one ends while it enlarges pictures is gone at once", [] {
        const int kTries = 100;
        const double kAtOnceSeconds = 1, kLongestHeadStart = 0.05;
        std::mt19937 random(1);
        std::uniform_real_distribution<double> headStart(0, kLongestHeadStart);
        const int signals[] = {SIGTERM, SIGINT, SIGHUP};
        int late = 0;
        for (int i = 0; i < kTries; ++i) {
            const int signal = signals[i % 3];
            EnlargingProgram program;
            CHECK_MSG(program.isEnlarging(), "it never enlarged a picture");
            if (!program.isEnlarging()) return;
            pause(headStart(random));
            int endedBy = 0;
            const double took = program.secondsToEndAfter(signal, endedBy);
            late += took > kAtOnceSeconds;
            CHECK_MSG(endedBy == signal, "signal " + number(signal) + " ended it as " + number(endedBy));
        }
        CHECK_MSG(late == 0, number(late) + " of " + number(kTries) + " took more than a second");
    });
}
