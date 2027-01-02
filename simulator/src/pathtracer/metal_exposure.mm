#include "metal_exposure.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <cstring>
#include <numeric>
#include <thread>

#include "automatic_exposure.h"
#include "film_curve.h"
#include "picture_memory.h"

namespace pathtracer {

namespace {

const uint kSamplesBeforePlanning = 16;
const uint kSamplesBeforeFirstEstimate = kSamplesBeforePlanning / 2;
const int kMaxPlannedRounds = 12;
const float kSafetyMarginOfAllowedNoise = 0.8f;
const double kPieceMs = 5;
const double kNoLightYet = -1;
const std::chrono::milliseconds kPauseBetweenPieces(1);

struct Programs {
    id<MTLComputePipelineState> exposeTiles, measureTileNoise;
    id<MTLComputePipelineState> exposeBatches, addBatchSums;
    id<MTLComputePipelineState> estimateNoiseOfAreas, rememberLight, measureNoiseOfOneSample;
    id<MTLComputePipelineState> planSamplesOfAreas, countBatchesWanted, listBatchesWanted;
    id<MTLComputePipelineState> splitLight, smoothLightATrous, joinLight, averageLight;
    id<MTLComputePipelineState> averageNearCells, averageFarCells, developPrint, developPrintOfSensor;
    id<MTLComputePipelineState> intersectAll;
};

Programs loadPrograms(bool forBentView) {
    Chip& chip = Chip::instance();
    Programs loaded;
    loaded.exposeTiles = chip.program(@"exposeTiles", forBentView);
    loaded.measureTileNoise = chip.program(@"measureTileNoise", forBentView);
    loaded.exposeBatches = chip.program(@"exposeBatches", forBentView);
    loaded.addBatchSums = chip.program(@"addBatchSums", forBentView);
    loaded.estimateNoiseOfAreas = chip.program(@"estimateNoiseOfAreas", forBentView);
    loaded.rememberLight = chip.program(@"rememberLight", forBentView);
    loaded.measureNoiseOfOneSample = chip.program(@"measureNoiseOfOneSample", forBentView);
    loaded.planSamplesOfAreas = chip.program(@"planSamplesOfAreas", forBentView);
    loaded.countBatchesWanted = chip.program(@"countBatchesWanted", forBentView);
    loaded.listBatchesWanted = chip.program(@"listBatchesWanted", forBentView);
    loaded.splitLight = chip.program(@"splitLight", forBentView);
    loaded.smoothLightATrous = chip.program(@"smoothLightATrous", forBentView);
    loaded.joinLight = chip.program(@"joinLight", forBentView);
    loaded.averageLight = chip.program(@"averageLight", forBentView);
    loaded.averageNearCells = chip.program(@"averageNearCells", forBentView);
    loaded.averageFarCells = chip.program(@"averageFarCells", forBentView);
    loaded.developPrint = chip.program(@"developPrint", forBentView);
    loaded.developPrintOfSensor = chip.program(@"developPrintOfSensor", forBentView);
    loaded.intersectAll = chip.program(@"intersectAll", forBentView);
    return loaded;
}

const Programs& programs(bool forBentView = false) {
    static const Programs straight = loadPrograms(false);
    if (!forBentView) return straight;
    static const Programs bent = loadPrograms(true);
    return bent;
}

void loadProgramsOnce() { programs(); }

bool run(const std::vector<Chip::Work>& works, double& ms) {
    return Chip::instance().runAll(works, Chip::PieceKind::Refined, ms);
}

void dispatch(id<MTLComputeCommandEncoder> encoder, id<MTLComputePipelineState> program, MTLSize threads,
              MTLSize threadsPerGroup) {
    [encoder setComputePipelineState:program];
    [encoder dispatchThreads:threads threadsPerThreadgroup:threadsPerGroup];
}

}

struct MetalExposure::Implementation {
    enum class Mode { FixedSamples, UntilTilesAreClean, UntilFilteredPictureIsClean };
    enum class Outcome { Finished, Stopped, ChipFailed };
    enum class FilterRound { GuidedByItself, GuidedByFirstRound };
    enum class Planning { None, MoreSamples };

    std::shared_ptr<const World> world;
    View view;
    Settings settings;
    Mode mode;
    double maxExposeMs = 0;

    Chip::ThingsOnChip things;
    std::optional<PictureMemory> memory;
    uint tilesAcross, tilesDown;

    std::vector<uint32_t> uncleanTiles;
    uint samplesPerPixelDone = 0;
    uint samplesPerPixelAfterPass = 0;
    size_t tilesTracedInPass = 0;

    int plannedRounds = 0;
    double samplesPlannedInRound = 0;
    int rowsListed = 0;
    uint batchesListed = 0;
    uint batchesTraced = 0;

    double totalSamplesTraced = 0;
    double totalSamplesInLight = kNoLightYet;
    float worstNoiseOutOf255 = 255;
    bool done = false;
    int chipFailures = 0;
    std::string failure;
    Times times;

    Implementation(std::shared_ptr<const World> newWorld, const View& newView, const Settings& newSettings);
    ~Implementation();

    std::string whyUnusable() const;
    void startOver();
    void startOverOrGiveUp();
    Outcome expose(uint samples, const std::atomic<bool>* stop);
    bool makePrint();
    bool filterNewSamples(double& ms);

private:
    uint maxSamplesInPasses() const;
    Outcome tracePassOverTiles(uint samples, const std::atomic<bool>* stop);
    Outcome traceUncleanTiles(uint samples, const std::atomic<bool>* stop);
    double pixelsInUncleanTiles() const;
    bool updateUncleanTiles();

    Outcome tracePlannedRound(const std::atomic<bool>* stop);
    bool startPlannedRound();
    bool listNextRows();
    bool traceNextBatches();
    void finishPlannedRound();
    bool filterAndEstimateNoise(Planning planning);

    std::vector<Chip::Work> filteringSamples() const;
    Chip::Work splittingLight() const;
    void addSmoothing(FilterRound round, std::vector<Chip::Work>& works) const;
    Chip::Work smoothing(FilterRound round, int spacing, const SplitLight& from, const SplitLight& to) const;
    Chip::Work joiningLight() const;
    Chip::Work developing(const Sensor& sensor) const;

    bool tracePiece(double samples, const Chip::Work& work);
    Shot shotOf(uint firstSample, uint samples) const;
    SamplePlan samplePlan() const;
    void bindScene(id<MTLComputeCommandEncoder> encoder, const Shot& shot) const;
    void bindSampleSums(id<MTLComputeCommandEncoder> encoder, const Shot& shot) const;
    void bindPlan(id<MTLComputeCommandEncoder> encoder) const;
    void dispatchPerPixel(id<MTLComputeCommandEncoder> encoder, id<MTLComputePipelineState> program) const;
};

MetalExposure::Implementation::Implementation(std::shared_ptr<const World> newWorld, const View& newView,
                                              const Settings& newSettings)
    : world(std::move(newWorld)), view(newView), settings(newSettings) {
    if (settings.samplesPerPixel > 0) {
        mode = Mode::FixedSamples;
    } else {
        mode = settings.skipsNoiseFilter ? Mode::UntilTilesAreClean : Mode::UntilFilteredPictureIsClean;
    }
    tilesAcross = cellsToCover(view.width, kTilePixels);
    tilesDown = cellsToCover(view.height, kTilePixels);
    loadProgramsOnce();
    things = Chip::instance().arrange(*world);
    memory = PictureMemoryCache::instance().takeOrAllocate(view.width, view.height);
    failure = whyUnusable();
    done = !failure.empty();
    if (!done) startOver();
}

MetalExposure::Implementation::~Implementation() {
    if (memory) PictureMemoryCache::instance().giveBack(*memory);
}

std::string MetalExposure::Implementation::whyUnusable() const {
    const Chip& chip = Chip::instance();
    if (!chip.whyUnavailable(view.isBent).empty()) return chip.whyUnavailable(view.isBent);
    if (!things.structure) return "the graphics chip did not take in the arm's shapes";
    if (!memory) return "the graphics chip has no room for the picture";
    return "";
}

void MetalExposure::Implementation::startOver() {
    uncleanTiles.resize(static_cast<size_t>(tilesAcross) * tilesDown);
    std::iota(uncleanTiles.begin(), uncleanTiles.end(), 0u);
    samplesPerPixelDone = 0;
    samplesPerPixelAfterPass = 0;
    tilesTracedInPass = 0;
    plannedRounds = 0;
    rowsListed = view.height;
    batchesListed = 0;
    batchesTraced = 0;
    totalSamplesTraced = 0;
    totalSamplesInLight = kNoLightYet;
    std::memset(memory->areas.contents, 0, memory->areas.length);
    std::memset(memory->notFinite.contents, 0, memory->notFinite.length);
}

void MetalExposure::Implementation::startOverOrGiveUp() {
    startOver();
    ++chipFailures;
    if (chipFailures < kMaxAttempts) return;
    failure = kGaveUpOnAllAttempts;
    done = true;
}

bool MetalExposure::Implementation::tracePiece(double samples, const Chip::Work& work) {
    double ms = 0;
    if (!run({work}, ms) || things.buildCommands.status != MTLCommandBufferStatusCompleted) return false;
    times.samples += ms;
    Chip::instance().learnSpeed(samples, ms);
    std::this_thread::sleep_for(kPauseBetweenPieces);
    return true;
}

Shot MetalExposure::Implementation::shotOf(uint firstSample, uint samples) const {
    Shot shot;
    shot.width = view.width;
    shot.height = view.height;
    shot.firstSample = firstSample;
    shot.samples = samples;
    shot.seed = settings.seed;
    shot.mostBounces = settings.mostBounces;
    shot.tilesAcross = tilesAcross;
    shot.usesBlueNoise = settings.usesBlueNoise;
    shot.log2OfRandomSequenceLength = log2OfRandomSequenceLength(settings);
    shot.exposure = view.sensor.exposure;
    return shot;
}

SamplePlan MetalExposure::Implementation::samplePlan() const {
    SamplePlan plan;
    plan.width = view.width;
    plan.height = view.height;
    plan.areasAcross = cellsToCover(view.width, kAreaPixels);
    plan.areasDown = cellsToCover(view.height, kAreaPixels);
    plan.allowedNoiseOutOf255 = settings.allowedNoiseOutOf255 * kSafetyMarginOfAllowedNoise;
    plan.maxSamplesPerPixel = kMaxSamplesPlannedPerPixel;
    plan.exposure = view.sensor.exposure;
    return plan;
}

void MetalExposure::Implementation::dispatchPerPixel(id<MTLComputeCommandEncoder> encoder,
                                                     id<MTLComputePipelineState> program) const {
    dispatch(encoder, program, MTLSizeMake(view.width, view.height, 1), MTLSizeMake(16, 16, 1));
}

void MetalExposure::Implementation::bindSampleSums(id<MTLComputeCommandEncoder> encoder, const Shot& shot) const {
    [encoder setBytes:&shot length:sizeof shot atIndex:kShotBuffer];
    [encoder setBuffer:memory->pixels offset:0 atIndex:kPixelsBuffer];
    [encoder setBuffer:memory->counts offset:0 atIndex:kCountsBuffer];
}

void MetalExposure::Implementation::bindScene(id<MTLComputeCommandEncoder> encoder, const Shot& shot) const {
    bindSampleSums(encoder, shot);
    [encoder setBytes:&view length:sizeof view atIndex:kViewBuffer];
    Chip::instance().bindRoom(encoder, world->room);
    [encoder setBuffer:Chip::instance().coatReflectance() offset:0 atIndex:kCoatReflectanceBuffer];
    [encoder setAccelerationStructure:things.structure atBufferIndex:kThingsBuffer];
    [encoder setBuffer:things.placements offset:0 atIndex:kPlacementsBuffer];
    [encoder setBuffer:things.meshes offset:0 atIndex:kMeshesBuffer];
    [encoder setBuffer:memory->notFinite offset:0 atIndex:kNotFiniteBuffer];
}

void MetalExposure::Implementation::bindPlan(id<MTLComputeCommandEncoder> encoder) const {
    const SamplePlan plan = samplePlan();
    [encoder setBytes:&plan length:sizeof plan atIndex:kSamplePlanBuffer];
    [encoder setBuffer:memory->pixels offset:0 atIndex:kPixelsBuffer];
    [encoder setBuffer:memory->counts offset:0 atIndex:kCountsBuffer];
    [encoder setTexture:memory->light atIndex:kLightTexture];
    [encoder setBuffer:memory->batchesWanted offset:0 atIndex:kBatchesWantedBuffer];
    [encoder setBuffer:memory->batchesInRow offset:0 atIndex:kBatchesInRowBuffer];
    [encoder setBuffer:memory->areas offset:0 atIndex:kAreasBuffer];
    [encoder setTexture:memory->filteredTwice.matteAndNoise atIndex:kMatteLightTexture];
    [encoder setTexture:memory->filteredTwice.restAndNoise atIndex:kRestTexture];
    [encoder setTexture:memory->lightBefore atIndex:kLightBeforeTexture];
    [encoder setTexture:memory->shapeThenNoiseOfOneSample atIndex:kNoiseOfOneSampleTexture];
}

uint MetalExposure::Implementation::maxSamplesInPasses() const {
    switch (mode) {
        case Mode::FixedSamples: return settings.samplesPerPixel;
        case Mode::UntilTilesAreClean: return kMaxSamplesPerPixel;
        case Mode::UntilFilteredPictureIsClean: return kSamplesBeforePlanning;
    }
}

MetalExposure::Implementation::Outcome MetalExposure::Implementation::expose(uint samples,
                                                                             const std::atomic<bool>* stop) {
    return samplesPerPixelDone < maxSamplesInPasses() ? tracePassOverTiles(samples, stop) : tracePlannedRound(stop);
}

MetalExposure::Implementation::Outcome MetalExposure::Implementation::tracePassOverTiles(
    uint samples, const std::atomic<bool>* stop) {
    const bool willPlan = mode == Mode::UntilFilteredPictureIsClean;
    const bool isBeforeFirstEstimate = willPlan && samplesPerPixelDone < kSamplesBeforeFirstEstimate;
    if (tilesTracedInPass == 0) {
        const uint mostNow = isBeforeFirstEstimate ? kSamplesBeforeFirstEstimate : maxSamplesInPasses();
        samplesPerPixelAfterPass = std::min(samplesPerPixelDone + samples, mostNow);
    }
    const uint samplesInPass = samplesPerPixelAfterPass - samplesPerPixelDone;
    const Outcome outcome = traceUncleanTiles(samplesInPass, stop);
    if (outcome != Outcome::Finished) return outcome;
    totalSamplesTraced += pixelsInUncleanTiles() * samplesInPass;
    samplesPerPixelDone = samplesPerPixelAfterPass;
    tilesTracedInPass = 0;
    if (willPlan) {
        const bool isTimeToEstimate = samplesPerPixelDone == kSamplesBeforeFirstEstimate;
        if (isTimeToEstimate && !filterAndEstimateNoise(Planning::None)) return Outcome::ChipFailed;
        return Outcome::Finished;
    }
    if (mode == Mode::UntilTilesAreClean && !updateUncleanTiles()) return Outcome::ChipFailed;
    done = uncleanTiles.empty() || samplesPerPixelDone == maxSamplesInPasses();
    return Outcome::Finished;
}

MetalExposure::Implementation::Outcome MetalExposure::Implementation::traceUncleanTiles(
    uint samples, const std::atomic<bool>* stop) {
    std::copy(uncleanTiles.begin(), uncleanTiles.end(), static_cast<uint32_t*>(memory->tiles.contents));
    const double samplesPerTile = kTilePixels * kTilePixels * samples;
    while (tilesTracedInPass < uncleanTiles.size()) {
        if (stop && *stop) return Outcome::Stopped;
        const double tilesPerPiece = Chip::instance().samplesPerMs() * kPieceMs / samplesPerTile;
        const size_t tiles =
            std::min(uncleanTiles.size() - tilesTracedInPass, static_cast<size_t>(std::max(1.0, tilesPerPiece)));
        const bool traced = tracePiece(tiles * samplesPerTile, [&](id<MTLComputeCommandEncoder> encoder) {
            bindScene(encoder, shotOf(samplesPerPixelDone, samples));
            [encoder setBuffer:memory->tiles offset:tilesTracedInPass * sizeof(uint32_t) atIndex:kTilesBuffer];
            [encoder setComputePipelineState:programs(view.isBent).exposeTiles];
            [encoder dispatchThreadgroups:MTLSizeMake(tiles, 1, 1)
                    threadsPerThreadgroup:MTLSizeMake(kTilePixels, kTilePixels, 1)];
        });
        if (!traced) return Outcome::ChipFailed;
        tilesTracedInPass += tiles;
    }
    return Outcome::Finished;
}

double MetalExposure::Implementation::pixelsInUncleanTiles() const {
    double pixels = 0;
    for (const uint tile : uncleanTiles) {
        const uint x = tile % tilesAcross * kTilePixels;
        const uint y = tile / tilesAcross * kTilePixels;
        const uint width = std::min(kTilePixels, view.width - x);
        const uint height = std::min(kTilePixels, view.height - y);
        pixels += width * height;
    }
    return pixels;
}

bool MetalExposure::Implementation::updateUncleanTiles() {
    const auto measuring = [&](id<MTLComputeCommandEncoder> encoder) {
        const NSUInteger kMostSimdGroups = 32;
        bindSampleSums(encoder, shotOf(0, 0));
        [encoder setBuffer:memory->tiles offset:0 atIndex:kTilesBuffer];
        [encoder setBuffer:memory->tileNoise offset:0 atIndex:kTileNoiseBuffer];
        [encoder setThreadgroupMemoryLength:kMostSimdGroups * sizeof(float2) atIndex:0];
        [encoder setComputePipelineState:programs(view.isBent).measureTileNoise];
        [encoder dispatchThreadgroups:MTLSizeMake(uncleanTiles.size(), 1, 1)
                threadsPerThreadgroup:MTLSizeMake(kTilePixels, kTilePixels, 1)];
    };
    if (!run({measuring}, times.samples)) return false;
    const auto* noise = static_cast<const float*>(memory->tileNoise.contents);
    if (samplesPerPixelDone >= kMinSamplesToEstimateNoise) {
        const auto isClean = [&](uint tile) { return noise[tile] <= settings.allowedNoiseOutOf255; };
        uncleanTiles.erase(std::remove_if(uncleanTiles.begin(), uncleanTiles.end(), isClean), uncleanTiles.end());
    }
    worstNoiseOutOf255 = 0;
    for (const uint tile : uncleanTiles) worstNoiseOutOf255 = std::max(worstNoiseOutOf255, noise[tile]);
    return true;
}

MetalExposure::Implementation::Outcome MetalExposure::Implementation::tracePlannedRound(
    const std::atomic<bool>* stop) {
    const bool roundIsTraced = batchesTraced == batchesListed && rowsListed == view.height;
    if (roundIsTraced && !startPlannedRound()) return Outcome::ChipFailed;
    const auto started = std::chrono::steady_clock::now();
    while (batchesTraced < batchesListed || rowsListed < view.height) {
        if (stop && *stop) return Outcome::Stopped;
        const std::chrono::duration<double, std::milli> elapsed = std::chrono::steady_clock::now() - started;
        if (maxExposeMs > 0 && elapsed.count() > maxExposeMs) return Outcome::Stopped;
        if (batchesTraced == batchesListed && !listNextRows()) return Outcome::ChipFailed;
        if (batchesListed > 0 && !traceNextBatches()) return Outcome::ChipFailed;
    }
    finishPlannedRound();
    return Outcome::Finished;
}

bool MetalExposure::Implementation::startPlannedRound() {
    if (!filterAndEstimateNoise(Planning::MoreSamples)) return false;
    const auto* batchesInRow = static_cast<const uint32_t*>(memory->batchesInRow.contents);
    samplesPlannedInRound = std::accumulate(batchesInRow, batchesInRow + view.height, 0.0) * kSamplesPerBatch;
    rowsListed = 0;
    batchesListed = 0;
    batchesTraced = 0;
    return true;
}

bool MetalExposure::Implementation::filterAndEstimateNoise(Planning planning) {
    if (!filterNewSamples(times.samples)) return false;
    std::memset(memory->batchesInRow.contents, 0, memory->batchesInRow.length);
    const auto estimating = [&](id<MTLComputeCommandEncoder> encoder) {
        const SamplePlan plan = samplePlan();
        const MTLSize areas = MTLSizeMake(plan.areasAcross, plan.areasDown, 1);
        const MTLSize areasPerGroup = MTLSizeMake(8, 4, 1);
        bindPlan(encoder);
        dispatch(encoder, programs(view.isBent).estimateNoiseOfAreas, areas, areasPerGroup);
        dispatchPerPixel(encoder, programs(view.isBent).rememberLight);
        if (planning == Planning::None) return;
        dispatchPerPixel(encoder, programs(view.isBent).measureNoiseOfOneSample);
        dispatch(encoder, programs(view.isBent).planSamplesOfAreas, areas, areasPerGroup);
        dispatchPerPixel(encoder, programs(view.isBent).countBatchesWanted);
    };
    return run({estimating}, times.samples);
}

bool MetalExposure::Implementation::listNextRows() {
    const auto* batchesInRow = static_cast<const uint32_t*>(memory->batchesInRow.contents);
    const size_t mostBatches = memory->batchList.length / sizeof(uint32_t);
    const int firstRow = rowsListed;
    batchesListed = 0;
    batchesTraced = 0;
    while (rowsListed < view.height && batchesListed + batchesInRow[rowsListed] <= mostBatches) {
        batchesListed += batchesInRow[rowsListed];
        ++rowsListed;
    }
    if (batchesListed == 0) return true;
    *static_cast<uint32_t*>(memory->batchListLength.contents) = 0;
    const auto listing = [&](id<MTLComputeCommandEncoder> encoder) {
        bindPlan(encoder);
        [encoder setBuffer:memory->batchList offset:0 atIndex:kBatchListBuffer];
        [encoder setBuffer:memory->batchListLength offset:0 atIndex:kBatchListLengthBuffer];
        [encoder setBytes:&firstRow length:sizeof firstRow atIndex:kFirstRowBuffer];
        dispatch(encoder, programs(view.isBent).listBatchesWanted, MTLSizeMake(view.width, rowsListed - firstRow, 1),
                 MTLSizeMake(16, 16, 1));
    };
    return run({listing}, times.samples);
}

bool MetalExposure::Implementation::traceNextBatches() {
    const double batchesPerPiece = Chip::instance().samplesPerMs() * kPieceMs / kSamplesPerBatch;
    const uint mostInPiece = std::min(kMaxBatchesPerPiece, static_cast<uint>(std::max(64.0, batchesPerPiece)));
    const uint batches = std::min(batchesListed - batchesTraced, mostInPiece);
    const double samples = static_cast<double>(batches) * kSamplesPerBatch;
    const bool traced = tracePiece(samples, [&](id<MTLComputeCommandEncoder> encoder) {
        bindScene(encoder, shotOf(0, 0));
        [encoder setBuffer:memory->batchList offset:batchesTraced * sizeof(uint32_t) atIndex:kBatchListBuffer];
        [encoder setBuffer:memory->batchSums offset:0 atIndex:kBatchSumsBuffer];
        dispatch(encoder, programs(view.isBent).exposeBatches, MTLSizeMake(batches, 1, 1), MTLSizeMake(64, 1, 1));
        dispatch(encoder, programs(view.isBent).addBatchSums, MTLSizeMake(batches, 1, 1), MTLSizeMake(64, 1, 1));
    });
    if (!traced) return false;
    batchesTraced += batches;
    totalSamplesTraced += samples;
    return true;
}

void MetalExposure::Implementation::finishPlannedRound() {
    const bool plannedUnderOnePercent = samplesPlannedInRound * 100 < totalSamplesTraced;
    const auto* areas = static_cast<const Area*>(memory->areas.contents);
    float worstSquaredNoiseOverAllowed = 0;
    for (size_t i = 0; i < memory->areas.length / sizeof(Area); ++i) {
        worstSquaredNoiseOverAllowed = std::max(worstSquaredNoiseOverAllowed, areas[i].squaredNoiseOverAllowed);
    }
    worstNoiseOutOf255 = settings.allowedNoiseOutOf255;
    if (!plannedUnderOnePercent) worstNoiseOutOf255 *= std::sqrt(worstSquaredNoiseOverAllowed);
    ++plannedRounds;
    done = plannedUnderOnePercent || plannedRounds >= kMaxPlannedRounds;
}

bool MetalExposure::Implementation::filterNewSamples(double& ms) {
    if (totalSamplesInLight == totalSamplesTraced) return true;
    const bool completed = run(filteringSamples(), ms);
    totalSamplesInLight = completed ? totalSamplesTraced : kNoLightYet;
    return completed;
}

std::vector<Chip::Work> MetalExposure::Implementation::filteringSamples() const {
    if (settings.skipsNoiseFilter) {
        return {[this](id<MTLComputeCommandEncoder> encoder) {
            bindSampleSums(encoder, shotOf(0, 0));
            [encoder setTexture:memory->light atIndex:kLightTexture];
            dispatchPerPixel(encoder, programs(view.isBent).averageLight);
        }};
    }
    std::vector<Chip::Work> works;
    works.push_back(splittingLight());
    addSmoothing(FilterRound::GuidedByItself, works);
    works.push_back(splittingLight());
    addSmoothing(FilterRound::GuidedByFirstRound, works);
    works.push_back(joiningLight());
    return works;
}

void MetalExposure::Implementation::addSmoothing(FilterRound round, std::vector<Chip::Work>& works) const {
    const bool isFirst = round == FilterRound::GuidedByItself;
    const size_t kPasses = 5;
    static_assert(kPasses % 2 == 1, "the passes take turns, and the last one has to write to the result");
    using Spacings = std::array<int, kPasses>;
    const Spacings spacings = isFirst ? Spacings{1, 2, 4, 8, 16} : Spacings{16, 8, 4, 2, 1};
    const SplitLight* from = &memory->unfiltered;
    const SplitLight* to = isFirst ? &memory->filteredOnce : &memory->filteredTwice;
    for (const int spacing : spacings) {
        works.push_back(smoothing(round, spacing, *from, *to));
        std::swap(from, to);
    }
}

Chip::Work MetalExposure::Implementation::splittingLight() const {
    return [this](id<MTLComputeCommandEncoder> encoder) {
        bindSampleSums(encoder, shotOf(0, 0));
        [encoder setTexture:memory->unfiltered.matteAndNoise atIndex:kMatteLightOutTexture];
        [encoder setTexture:memory->unfiltered.restAndNoise atIndex:kRestOutTexture];
        [encoder setTexture:memory->shapeThenNoiseOfOneSample atIndex:kShapeTexture];
        dispatchPerPixel(encoder, programs(view.isBent).splitLight);
    };
}

Chip::Work MetalExposure::Implementation::smoothing(FilterRound round, int spacing, const SplitLight& from,
                                                    const SplitLight& to) const {
    return [=](id<MTLComputeCommandEncoder> encoder) {
        const bool isFirst = round == FilterRound::GuidedByItself;
        const SplitLight& guide = isFirst ? from : memory->filteredOnce;
        FilterStep step;
        step.width = view.width;
        step.height = view.height;
        step.spacing = spacing;
        step.allowedNoiseMultiples = isFirst ? 3.0f : 4.0f;
        step.shiftsNeighboursRandomly = !isFirst && spacing > 1;
        [encoder setBytes:&view length:sizeof view atIndex:kViewBuffer];
        [encoder setBytes:&step length:sizeof step atIndex:kFilterStepBuffer];
        [encoder setTexture:from.matteAndNoise atIndex:kMatteLightTexture];
        [encoder setTexture:from.restAndNoise atIndex:kRestTexture];
        [encoder setTexture:memory->shapeThenNoiseOfOneSample atIndex:kShapeTexture];
        [encoder setTexture:to.matteAndNoise atIndex:kMatteLightOutTexture];
        [encoder setTexture:to.restAndNoise atIndex:kRestOutTexture];
        [encoder setTexture:guide.matteAndNoise atIndex:kMatteGuideTexture];
        [encoder setTexture:guide.restAndNoise atIndex:kRestGuideTexture];
        dispatchPerPixel(encoder, programs(view.isBent).smoothLightATrous);
    };
}

Chip::Work MetalExposure::Implementation::joiningLight() const {
    return [this](id<MTLComputeCommandEncoder> encoder) {
        bindSampleSums(encoder, shotOf(0, 0));
        [encoder setTexture:memory->light atIndex:kLightTexture];
        [encoder setTexture:memory->filteredTwice.matteAndNoise atIndex:kMatteLightTexture];
        [encoder setTexture:memory->filteredTwice.restAndNoise atIndex:kRestTexture];
        dispatchPerPixel(encoder, programs(view.isBent).joinLight);
    };
}

Chip::Work MetalExposure::Implementation::developing(const Sensor& sensor) const {
    return [this, sensor](id<MTLComputeCommandEncoder> encoder) {
        const int nearCellPixels = nearBloomCellPixels(view.width, view.height);
        const BloomGrid nearGrid = bloomGridOver(view.width, view.height, nearCellPixels);
        const BloomGrid farGrid = bloomGridOver(view.width, view.height, nearCellPixels * kNearCellsPerFarCell);
        const MTLSize cellsPerGroup = MTLSizeMake(8, 4, 1);
        [encoder setTexture:memory->light atIndex:kLightTexture];
        [encoder setBytes:&nearGrid length:sizeof nearGrid atIndex:kNearGridBuffer];
        [encoder setBuffer:memory->nearBloom offset:0 atIndex:kNearBloomBuffer];
        [encoder setBytes:&farGrid length:sizeof farGrid atIndex:kFarGridBuffer];
        [encoder setBuffer:memory->farBloom offset:0 atIndex:kFarBloomBuffer];
        [encoder setBuffer:memory->print offset:0 atIndex:kPrintBuffer];
        [encoder setBytes:&sensor length:sizeof sensor atIndex:kSensorBuffer];
        dispatch(encoder, programs(view.isBent).averageNearCells, MTLSizeMake(nearGrid.cells.x, nearGrid.cells.y, 1),
                 cellsPerGroup);
        dispatch(encoder, programs(view.isBent).averageFarCells, MTLSizeMake(farGrid.cells.x, farGrid.cells.y, 1), cellsPerGroup);
        dispatchPerPixel(encoder, changesPicture(sensor) ? programs(view.isBent).developPrintOfSensor : programs(view.isBent).developPrint);
    };
}

bool MetalExposure::Implementation::makePrint() {
    if (!failure.empty()) return false;
    for (int attempt = 0; attempt < kMaxAttempts; ++attempt) {
        times.filter = 0;
        times.develop = 0;
        Sensor sensor = view.sensor;
        bool isPrinted = filterNewSamples(times.filter) && run({developing(sensor)}, times.develop);
        if (isPrinted && isAutomatic(view.automatic)) {
            const auto* coarseLight = static_cast<const float4*>(memory->farBloom.contents);
            sensor.exposure = exposureFor({coarseLight, view.width, view.height, farBloomCellPixels(view.width, view.height)}, view.automatic);
            double again = 0;
            isPrinted = run({developing(sensor)}, again);
            times.develop += again;
        }
        if (isPrinted) return true;
    }
    failure = kGaveUpOnAllAttempts;
    done = true;
    return false;
}

bool MetalExposure::available(std::string* why) {
    loadProgramsOnce();
    const std::string& reason = Chip::instance().whyUnavailable();
    if (why) *why = reason;
    return reason.empty();
}

void MetalExposure::loadShapes(const World& world) { Chip::instance().addNewShapes(world); }

void MetalExposure::releaseMemory() {
    @autoreleasepool {
        PictureMemoryCache::instance().release();
    }
}

MetalExposure::MetalExposure(std::shared_ptr<const World> world, const View& view, const Settings& settings) {
    @autoreleasepool {
        implementation_ = std::make_unique<Implementation>(std::move(world), view, settings);
    }
}

MetalExposure::~MetalExposure() = default;

bool MetalExposure::expose(int samples, const std::atomic<bool>* stop) {
    if (implementation_->done) return false;
    @autoreleasepool {
        const Implementation::Outcome outcome = implementation_->expose(static_cast<uint>(samples), stop);
        if (outcome == Implementation::Outcome::ChipFailed) implementation_->startOverOrGiveUp();
    }
    return !implementation_->done;
}

void MetalExposure::setMaxExposeMilliseconds(double milliseconds) { implementation_->maxExposeMs = milliseconds; }

bool MetalExposure::done() const { return implementation_->done; }

std::string MetalExposure::failure() const { return implementation_->failure; }

float MetalExposure::worstNoiseOutOf255() const { return implementation_->worstNoiseOutOf255; }

MetalExposure::Times MetalExposure::times() const { return implementation_->times; }

double MetalExposure::samplesPerPixel() const {
    const View& view = implementation_->view;
    return implementation_->totalSamplesTraced / (static_cast<double>(view.width) * view.height);
}

long long MetalExposure::nonFiniteSamples() const {
    if (!implementation_->memory) return 0;
    const auto* notFinite = static_cast<const uint32_t*>(implementation_->memory->notFinite.contents);
    return std::accumulate(notFinite, notFinite + kNotFiniteCounters, 0LL);
}

Picture MetalExposure::picture() const {
    const View& view = implementation_->view;
    const size_t pixels = static_cast<size_t>(view.width) * view.height;
    Picture picture{view.width, view.height, std::vector<float3>(pixels)};
    @autoreleasepool {
        double ms = 0;
        if (!implementation_->memory) return picture;
        bool hasLight = false;
        for (int attempt = 0; attempt < kMaxAttempts && !hasLight; ++attempt) {
            hasLight = implementation_->filterNewSamples(ms);
        }
        if (!hasLight) return picture;
        Chip& chip = Chip::instance();
        id<MTLBuffer> copy = chip.newBuffer(pixels * sizeof(float4));
        id<MTLCommandBuffer> commands = [chip.queue() commandBuffer];
        id<MTLBlitCommandEncoder> encoder = [commands blitCommandEncoder];
        [encoder copyFromTexture:implementation_->memory->light
                         sourceSlice:0
                         sourceLevel:0
                        sourceOrigin:MTLOriginMake(0, 0, 0)
                          sourceSize:MTLSizeMake(view.width, view.height, 1)
                            toBuffer:copy
                   destinationOffset:0
              destinationBytesPerRow:view.width * sizeof(float4)
            destinationBytesPerImage:0];
        [encoder endEncoding];
        [commands commit];
        [commands waitUntilCompleted];
        const auto* light = static_cast<const float4*>(copy.contents);
        for (size_t i = 0; i < pixels; ++i) picture.light[i] = light[i].xyz;
    }
    return picture;
}

std::vector<unsigned char> MetalExposure::developedRgb() {
    @autoreleasepool {
        if (!implementation_->makePrint()) return {};
    }
    const id<MTLBuffer> print = implementation_->memory->print;
    const auto* bytes = static_cast<const unsigned char*>(print.contents);
    return std::vector<unsigned char>(bytes, bytes + print.length);
}

bool MetalExposure::developBgra(std::vector<unsigned char>& bgra) {
    @autoreleasepool {
        if (!implementation_->makePrint()) return false;
    }
    const View& view = implementation_->view;
    const size_t pixels = static_cast<size_t>(view.width) * view.height;
    bgra.resize(pixels * 4);
    const auto* from = static_cast<const unsigned char*>(implementation_->memory->print.contents);
    unsigned char* to = bgra.data();
    for (size_t i = 0; i < pixels; ++i) {
        to[0] = from[2];
        to[1] = from[1];
        to[2] = from[0];
        to[3] = 255;
        from += 3;
        to += 4;
    }
    return true;
}

std::vector<MetalExposure::RayHit> MetalExposure::intersect(const World& world, const std::vector<Ray>& rays) {
    std::vector<RayHit> hits(rays.size());
    if (rays.empty()) return hits;
    @autoreleasepool {
        Chip& chip = Chip::instance();
        const Chip::ThingsOnChip things = chip.arrange(world);
        id<MTLBuffer> raysOnChip = [chip.device() newBufferWithBytes:rays.data()
                                                              length:rays.size() * sizeof(Ray)
                                                             options:MTLResourceStorageModeShared];
        id<MTLBuffer> answersOnChip = chip.newBuffer(rays.size() * sizeof(RayAnswer));
        id<MTLCommandBuffer> commands = [chip.queue() commandBuffer];
        id<MTLComputeCommandEncoder> encoder = [commands computeCommandEncoder];
        [encoder setBuffer:raysOnChip offset:0 atIndex:kRaysBuffer];
        [encoder setBuffer:answersOnChip offset:0 atIndex:kRayAnswersBuffer];
        [encoder setAccelerationStructure:things.structure atBufferIndex:kThingsBuffer];
        dispatch(encoder, programs().intersectAll, MTLSizeMake(rays.size(), 1, 1), MTLSizeMake(64, 1, 1));
        [encoder endEncoding];
        [commands commit];
        [commands waitUntilCompleted];
        const auto* answers = static_cast<const RayAnswer*>(answersOnChip.contents);
        for (size_t i = 0; i < rays.size(); ++i) {
            const RayAnswer& answer = answers[i];
            World::Hit& hit = hits[i].hit;
            hit.thing = answer.thing;
            hit.triangle = answer.triangle;
            hit.u = answer.u;
            hit.v = answer.v;
            hit.distance = answer.thing < 0 ? kNoHitDistanceMetres : answer.distance;
            hits[i].isBlocked = answer.blocked;
        }
    }
    return hits;
}

}
