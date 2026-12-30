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
    photograph.pixels = engine.developedRgb();
    photograph.developMs = msSince(developing);
    return photograph;
}

bool saveTracedFiles(const Options& options, const pathtracer::Engine& engine, const TracedPhotograph& photograph,
                     int width, int height) {
    if (!options.traceLinearPath.empty() && !pathtracer::writePfm(options.traceLinearPath, engine.picture())) {
        std::fprintf(stderr, "Could not save %s\n", options.traceLinearPath.c_str());
        return false;
    }
    if (!writePng(options.tracedPath, width, height, photograph.pixels)) {
        std::fprintf(stderr, "Could not save %s\n", options.tracedPath.c_str());
        return false;
    }
    std::printf("Saved %s\n", options.tracedPath.c_str());
    return true;
}

}

bool traceToFile(const Options& options, const SceneView& scene, const std::vector<DrawItem>& items,
                 const MeshList& meshes, int width, int height) {
    const Clock::time_point tablesStarted = Clock::now();
    pathtracer::coatReflectanceTable();
    const double tablesMs = msSince(tablesStarted);

    const Clock::time_point shadersStarted = Clock::now();
    const bool useChip = !options.traceOnCpu && graphicsChipCanTrace();
    const double shadersMs = msSince(shadersStarted);

    const Clock::time_point meshesStarted = Clock::now();
    pathtracer::StudioSet set;
    const std::shared_ptr<const pathtracer::World> worldForPreparing =
        set.arrange(items, meshes, scene.lightRigIndex, scene.lampAt);
    if (useChip) pathtracer::MetalExposure::loadShapes(*worldForPreparing);
    const double meshesMs = msSince(meshesStarted);
    std::printf("Prepared: meshes %.0f ms, tables %.0f ms, shaders %.0f ms\n", meshesMs, tablesMs, shadersMs);

    const Clock::time_point started = Clock::now();
    const std::shared_ptr<const pathtracer::World> world =
        set.arrange(items, meshes, scene.lightRigIndex, scene.lampAt);
    const pathtracer::View view =
        pathtracer::viewOf(scene.eye, scene.target, scene.verticalFovRadians, width, height, scene.up);
    std::unique_ptr<pathtracer::Engine> engine;
    if (useChip) {
        engine = std::make_unique<pathtracer::MetalExposure>(world, view, options.traceSettings);
    } else {
        engine = std::make_unique<pathtracer::Exposure>(world, view, options.traceSettings);
    }
    const double buildMs = msSince(started);

    const Clock::time_point samplingStarted = Clock::now();
    TracedPhotograph photograph = takePhotograph(*engine, samplingStarted);
    const std::string failure = engine->failure();
    if (!failure.empty()) {
        sayTracingOnProcessor(failure);
        engine = std::make_unique<pathtracer::Exposure>(world, view, options.traceSettings);
        photograph = takePhotograph(*engine, samplingStarted);
    }
    const double totalMs = msSince(started);

    double denoiseMs = 0;
    const auto* const chipEngine = dynamic_cast<const pathtracer::MetalExposure*>(engine.get());
    if (chipEngine) {
        const pathtracer::MetalExposure::Times chip = chipEngine->times();
        if (!options.traceSettings.skipsNoiseFilter) denoiseMs = chip.filter;
        std::printf("On the chip: samples %.1f ms, filter %.1f ms, developing %.1f ms\n", chip.samples, chip.filter,
                    chip.develop);
    }
    std::printf("Traced %dx%d, %.0f samples, %s: total %.0f ms (build %.1f, sample %.0f, denoise %.0f, develop %.0f)\n",
                width, height, engine->samplesPerPixel(), chipEngine ? "metal" : "cpu", totalMs, buildMs,
                photograph.sampleMs, denoiseMs, photograph.developMs - denoiseMs);
    if (engine->nonFiniteSamples()) {
        std::fprintf(stderr, "%lld samples were not a number and were left out.\n", engine->nonFiniteSamples());
    }
    return saveTracedFiles(options, *engine, photograph, width, height);
}
