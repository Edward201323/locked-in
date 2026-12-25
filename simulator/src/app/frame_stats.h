#pragma once

#include <cstdio>
#include <deque>
#include <optional>
#include <string>
#include <vector>

#include "../camera.h"
#include "../renderer.h"
#include "../udp.h"
#include "options.h"

struct Readings {
    double samplesPerSecond = 0;
    double framesPerSecond = 0;
    double latencyMs = 0;
};

struct Latency {
    double sumSeconds = 0;
    long long count = 0;

    void add(double seconds);
    double meanMs() const;
};

class FrameStats {
public:
    explicit FrameStats(double startedAt);

    bool openFrameLog(const std::string& path);

    void beginFrame(double frameStart);
    void dontTimeThisFrame();
    void sampleDrawn(const Sample& sample);
    void pictureDrawn(const Progress* progress);
    void addBenchFrame(double renderMs, int width, int height);
    void workDone(double milliseconds);

    bool benchDone(int framesWanted) const;
    size_t benchFrames() const;

    std::optional<std::string> newTitleOncePerSecond(double now, const UdpReceiver& receiver, bool fixedPose);
    void printSummary(const Options& options, const Renderer& renderer, const UdpReceiver& receiver,
                      long long lastSampleNumber, const Pose& lastPose);

    const double startedAt;
    long long frames = 0;
    Readings readings;

private:
    void logFrame(double frameMs) const;
    void printBench(const std::string& style) const;
    void printSamples(const UdpReceiver& receiver, long long lastSampleNumber, const Pose& lastPose,
                      double seconds) const;

    std::FILE* frameLog_ = nullptr;
    std::vector<double> frameTimesMs_;
    double lastFrameStart_ = -1;
    double workMs_ = 0;
    long long drawnSampleNumber_ = -1;
    double drawnSampleAgeSeconds_ = 0;
    long drawnTracedView_ = 0;
    int drawnTracedWidth_ = 0;

    double titleMadeAt_;
    long long framesAtTitle_ = 0;
    long long samplesAtTitle_ = 0;
    Latency latencySinceTitle_;
    Latency latencyTotal_;

    std::vector<double> benchTimesMs_;
    int benchWidth_ = 0;
    int benchHeight_ = 0;
};

struct TracedView {
    long number;
    CameraPose camera;
    Pose pose;
    bool tableGrid;
    int width;
    int height;
};

class TracedViews {
public:
    void noteRequest(const Progress* progress, const CameraPose& camera, const Pose& pose, bool tableGrid, int width,
                     int height);
    const TracedView* onScreen(const Progress* progress) const;

    long requestsSeen = 0;

private:
    std::deque<TracedView> requested_;
};

bool tracingEnded(const Progress* progress);
