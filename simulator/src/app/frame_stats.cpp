#include "frame_stats.h"

#include <algorithm>
#include <chrono>
#include <filesystem>
#include <fstream>

#include <GLFW/glfw3.h>

#include "arm_model.h"

namespace {

const size_t kBenchWarmUpFrames = 20;
const size_t kMostTracedViews = 1000;

double unixNow() {
    return std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count();
}

struct TimeSpread {
    double median;
    double percentile95;
    double longest;
};

TimeSpread spreadOf(std::vector<double> times) {
    std::sort(times.begin(), times.end());
    return {times[times.size() / 2], times[static_cast<size_t>(0.95 * (times.size() - 1))], times.back()};
}

std::string firstLine(const std::filesystem::path& path) {
    std::ifstream file(path);
    std::string line;
    std::getline(file, line);
    return line;
}

std::string textAfter(const std::string& start, const std::string& line) {
    return line.compare(0, start.size(), start) == 0 ? line.substr(start.size()) : "";
}

std::string branchOf(const std::filesystem::path& project) {
    // In a folder made by "git worktree add", .git is a file that says where git keeps its things.
    const std::filesystem::path git = project / ".git";
    const std::string elsewhere = textAfter("gitdir: ", firstLine(git));
    const std::string head = firstLine((elsewhere.empty() ? git : project / elsewhere) / "HEAD");
    const std::string branch = textAfter("ref: refs/heads/", head);
    return branch.empty() ? project.filename().string() + " (copy)" : branch;
}

}

const std::string& builtFromBranch() {
    static const std::string branch = branchOf(std::filesystem::path(DEFAULT_STREAMER_DIR).parent_path());
    return branch;
}

void Latency::add(double seconds) {
    sumSeconds += seconds;
    ++count;
}

double Latency::meanMs() const {
    return count ? sumSeconds / count * 1000 : 0;
}

FrameStats::FrameStats(double startedAt) : startedAt(startedAt), readingsTakenAt_(startedAt) {}

bool FrameStats::openFrameLog(const std::string& path) {
    if (path.empty()) return true;
    frameLog_ = std::fopen(path.c_str(), "w");
    if (!frameLog_) {
        std::fprintf(stderr, "Could not write %s\n", path.c_str());
        return false;
    }
    std::fprintf(frameLog_, "t_s,frame_ms,work_ms,sample_seq,sample_age_ms,traced,traced_width\n");
    return true;
}

void FrameStats::beginFrame(double frameStart) {
    if (lastFrameStart_) {
        const double frameMs = (frameStart - *lastFrameStart_) * 1000;
        frameTimesMs_.push_back(frameMs);
        if (frameLog_) logFrame(*lastFrameStart_ - startedAt, frameMs);
    }
    lastFrameStart_ = frameStart;
    drawnSampleNumber_ = -1;
}

void FrameStats::logFrame(double sinceStart, double frameMs) const {
    std::fprintf(frameLog_, "%.4f,%.3f,%.3f,", sinceStart, frameMs, workMs_);
    if (drawnSampleNumber_ >= 0) {
        std::fprintf(frameLog_, "%lld,%.3f,", drawnSampleNumber_, drawnSampleAgeSeconds_ * 1000);
    } else {
        std::fprintf(frameLog_, ",,");
    }
    if (drawnTracedView_ > 0) {
        std::fprintf(frameLog_, "%ld,%d\n", drawnTracedView_, drawnTracedWidth_);
    } else {
        std::fprintf(frameLog_, ",\n");
    }
}

void FrameStats::dontTimeThisFrame() {
    lastFrameStart_.reset();
}

void FrameStats::sampleDrawn(const Sample& sample) {
    drawnSampleAgeSeconds_ = unixNow() - sample.sentAtUnixSeconds;
    drawnSampleNumber_ = sample.seq;
    latencySinceReadings_.add(drawnSampleAgeSeconds_);
    latencyTotal_.add(drawnSampleAgeSeconds_);
}

void FrameStats::pictureDrawn(const Progress* progress) {
    drawnTracedView_ = progress ? progress->shownPictureNumber : 0;
    drawnTracedWidth_ = progress ? progress->shownWidthPixels : 0;
}

void FrameStats::addBenchFrame(double renderMs, int width, int height) {
    benchTimesMs_.push_back(renderMs);
    benchWidth_ = width;
    benchHeight_ = height;
}

void FrameStats::workDone(double milliseconds) {
    workMs_ = milliseconds;
}

bool FrameStats::benchDone(int framesWanted) const {
    return benchTimesMs_.size() >= framesWanted + kBenchWarmUpFrames;
}

size_t FrameStats::benchFrames() const {
    return benchTimesMs_.size();
}

bool FrameStats::updateReadingsEachSecond(double now, long long samplesReceived) {
    const double seconds = now - readingsTakenAt_;
    if (seconds < 1) return false;
    readings.framesPerSecond = (frames - framesAtReadings_) / seconds;
    readings.samplesPerSecond = (samplesReceived - samplesAtReadings_) / seconds;
    readings.latencyMs = latencySinceReadings_.meanMs();
    readingsTakenAt_ = now;
    framesAtReadings_ = frames;
    samplesAtReadings_ = samplesReceived;
    latencySinceReadings_ = {};
    return true;
}

std::string FrameStats::windowTitle(long long samplesLost, bool fixedPose) const {
    char title[200];
    const double fps = readings.framesPerSecond;
    if (fixedPose) {
        std::snprintf(title, sizeof title, "so-101 physics sim | fixed pose | %.0f fps", fps);
    } else if (readings.samplesPerSecond == 0) {
        std::snprintf(title, sizeof title, "so-101 physics sim | no samples arriving | %.0f fps", fps);
    } else {
        std::snprintf(title, sizeof title,
                      "so-101 physics sim | %.0f samples/s in | %.0f fps | latency %.1f ms | lost %lld",
                      readings.samplesPerSecond, fps, readings.latencyMs, samplesLost);
    }
    return builtFromBranch() + " | " + title;
}

void FrameStats::printSummary(const Options& options, const Renderer& renderer, const UdpReceiver& receiver,
                              long long lastSampleNumber, const Pose& lastPose) {
    const double seconds = glfwGetTime() - startedAt;
    std::printf("Drew %lld frames in %.1f s (%.1f fps).\n", frames, seconds, frames / seconds);
    if (frameTimesMs_.size() >= 2) {
        const TimeSpread spread = spreadOf(frameTimesMs_);
        std::printf("Frame time: median %.2f ms (%.0f fps), 95th percentile %.2f ms, longest %.2f ms.\n",
                    spread.median, 1000 / spread.median, spread.percentile95, spread.longest);
    }
    printBench(renderer.style());
    const Progress* const progress = renderer.progress();
    if (progress && !progress->failureReason.empty()) {
        std::printf("What was drawn is the Studio style. It could not be traced: %s.\n",
                    progress->failureReason.c_str());
    }
    if (frameLog_) {
        std::fclose(frameLog_);
        std::printf("Wrote %zu frames to %s\n", frameTimesMs_.size(), options.frameLogPath.c_str());
    }
    if (!options.fixedPose) printSamples(receiver, lastSampleNumber, lastPose, seconds);
}

void FrameStats::printBench(const std::string& style) const {
    if (benchTimesMs_.size() <= kBenchWarmUpFrames) return;
    const std::vector<double> times(benchTimesMs_.begin() + kBenchWarmUpFrames, benchTimesMs_.end());
    const TimeSpread spread = spreadOf(times);
    std::printf("Bench %s, %d x %d pixels, %zu frames: median %.2f ms, 95th percentile %.2f ms, longest %.2f ms.\n",
                style.c_str(), benchWidth_, benchHeight_, times.size(), spread.median, spread.percentile95,
                spread.longest);
}

void FrameStats::printSamples(const UdpReceiver& receiver, long long lastSampleNumber, const Pose& lastPose,
                              double seconds) const {
    std::printf("Received %lld samples (%.1f per second), %lld lost, %lld unreadable.\n", receiver.received,
                receiver.received / seconds, receiver.lost, receiver.malformed);
    if (latencyTotal_.count == 0) return;
    std::printf("Sample age when a frame picked it up: %.2f ms on average over %lld frames.\n", latencyTotal_.meanMs(),
                latencyTotal_.count);
    std::printf("Last sample: seq %lld,", lastSampleNumber);
    for (int k = 0; k < kAngleCount; ++k) {
        std::printf(" %s %+.1f deg,", kStreamedJointNames[k], lastPose[k] / kRadiansPerDegree);
    }
    std::printf(" gripper %.0f%%\n", lastPose[kGripper] * 100);
}

void TracedViews::noteRequest(const Progress* progress, const CameraPose& camera, const Pose& pose,
                              bool tableGrid, int lightRig, int width, int height) {
    if (!progress) return;
    if (progress->requestedPictureNumber != requestsSeen) {
        requestsSeen = progress->requestedPictureNumber;
        requested_.push_back({requestsSeen, camera, pose, tableGrid, lightRig, width, height});
    }
    while (!requested_.empty() &&
           (requested_.size() > kMostTracedViews || requested_.front().number < progress->shownPictureNumber)) {
        requested_.pop_front();
    }
}

const TracedView* TracedViews::onScreen(const Progress* progress) const {
    if (!progress) return nullptr;
    for (const TracedView& view : requested_) {
        if (view.number == progress->shownPictureNumber) return &view;
    }
    return nullptr;
}
