#include "trace_to_file.h"

#include <chrono>
#include <cstdio>
#include <memory>
#include <string>

#include "../pathtracer/exposure.h"
#include "../pathtracer/metal_exposure.h"
#include "../pathtracer/studio_set.h"
#include "../png.h"

namespace {

using Clock = std::chrono::steady_clock;

double msSince(Clock::time_point from) {
    return std::chrono::duration<double, std::milli>(Clock::now() - from).count();
}

void sayTracingOnProcessor(const std::string& reason) {
    std::fprintf(stderr, "Tracing on the processor instead: %s.\n", reason.c_str());
}

bool graphicsChipCanTrace() {
    std::string reason;
    if (pathtracer::MetalExposure::available(&reason)) return true;
    sayTracingOnProcessor(reason);
    return false;
}

struct TracedPhotograph {
    std::vector<unsigned char> pixels;
    double sampleMs = 0;
    double developMs = 0;
};

TracedPhotograph takePhotograph(pathtracer::Engine& engine, Clock::time_point samplingStarted) {
    TracedPhotograph photograph;
    while (engine.expose(16)) {
    }
    photograph.sampleMs = msSince(samplingStarted);
    const Clock::time_point developing = Clock::now();
    photograph.pixels = engine.print();
    photograph.developMs = msSince(developing);
    return photograph;
}

bool saveTracedFiles(const Options& options, const pathtracer::Engine& engine, const TracedPhotograph& photograph,
                     int width, int height) {
    if (!options.traceLinear.empty() && !pathtracer::writePfm(options.traceLinear, engine.picture())) {
        std::fprintf(stderr, "Could not save %s\n", options.traceLinear.c_str());
        return false;
    }
    if (!writePng(options.traced, width, height, photograph.pixels)) {
        std::fprintf(stderr, "Could not save %s\n", options.traced.c_str());
        return false;
    }
    std::printf("Saved %s\n", options.traced.c_str());
    return true;
}

}

bool traceToFile(const Options& options, const Scene& scene, const std::vector<DrawItem>& items,
                 const std::vector<SceneMesh>& meshes, int width, int height) {
    const Clock::time_point preparing = Clock::now();
    pathtracer::glossTable();
    const double tablesMs = msSince(preparing);
    const bool useChip = !options.traceOnCpu && graphicsChipCanTrace();
    const double shadersMs = msSince(preparing) - tablesMs;
    pathtracer::StudioSet set;
    const std::shared_ptr<const pathtracer::World> firstWorld = set.arrange(items, meshes, scene.tableGrid);
    if (useChip) pathtracer::MetalExposure::prepare(*firstWorld);
    const double meshesMs = msSince(preparing) - tablesMs - shadersMs;
    std::printf("Prepared: meshes %.0f ms, tables %.0f ms, shaders %.0f ms\n", meshesMs, tablesMs, shadersMs);

    const Clock::time_point started = Clock::now();
    const std::shared_ptr<const pathtracer::World> world = set.arrange(items, meshes, scene.tableGrid);
    const pathtracer::View view = pathtracer::viewOf(scene.eye, scene.target, scene.verticalFov, width, height);
    std::unique_ptr<pathtracer::Engine> engine;
    if (useChip) {
        engine = std::make_unique<pathtracer::MetalExposure>(world, view, options.trace);
    } else {
        engine = std::make_unique<pathtracer::Exposure>(world, view, options.trace);
    }
    const double buildMs = msSince(started);

    const Clock::time_point samplingStarted = Clock::now();
    TracedPhotograph photograph = takePhotograph(*engine, samplingStarted);
    const std::string failure = engine->failure();
    if (!failure.empty()) {
        sayTracingOnProcessor(failure);
        engine = std::make_unique<pathtracer::Exposure>(world, view, options.trace);
        photograph = takePhotograph(*engine, samplingStarted);
    }
    const double totalMs = msSince(started);

    double denoiseMs = 0;
    const auto* const chipEngine = dynamic_cast<const pathtracer::MetalExposure*>(engine.get());
    if (chipEngine) {
        const pathtracer::MetalExposure::Times chip = chipEngine->times();
        if (!options.trace.raw) denoiseMs = chip.filter;
        std::printf("On the chip: samples %.1f ms, filter %.1f ms, developing %.1f ms\n", chip.samples, chip.filter,
                    chip.develop);
    }
    std::printf("Traced %dx%d, %.0f samples, %s: total %.0f ms (build %.1f, sample %.0f, denoise %.0f, develop %.0f)\n",
                width, height, engine->samplesPerPixel(), chipEngine ? "metal" : "cpu", totalMs, buildMs,
                photograph.sampleMs, denoiseMs, photograph.developMs - denoiseMs);
    if (engine->lost()) {
        std::fprintf(stderr, "%lld samples were not a number and were left out.\n", engine->lost());
    }
    return saveTracedFiles(options, *engine, photograph, width, height);
}
