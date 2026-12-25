#include "metal_exposure.h"

#include <algorithm>
#include <chrono>
#include <cstring>
#include <numeric>
#include <thread>

#include "picture_memory.h"

namespace pathtracer {

namespace {

const uint kSamplesBeforePlanning = 16;
const uint kSamplesBeforeFirstComparison = kSamplesBeforePlanning / 2;
const int kMaxPlannedRounds = 12;
const float kSafetyMarginOfAllowedNoise = 0.8f;
const double kPieceMs = 5;
const std::chrono::milliseconds kPauseBetweenPieces(1);

const int kUnfiltered = 0;
const int kFilteredOnce = 1;
const int kFilteredTwice = 2;

struct Programs {
    id<MTLComputePipelineState> exposeTiles, measureTileNoise;
    id<MTLComputePipelineState> exposeBlocks, addBlockSums;
    id<MTLComputePipelineState> measureError, rememberLight, measureSampleSpread;
    id<MTLComputePipelineState> planSamplesOfAreas, countBlocksWanted, listBlocksWanted;
    id<MTLComputePipelineState> splitLight, smoothLight, joinLight, averageLight;
    id<MTLComputePipelineState> averageNearCells, averageFarCells, developPrint;
    id<MTLComputePipelineState> intersectAll;
};

const Programs& programs() {
    static const Programs programs = [] {
        Chip& chip = Chip::instance();
        Programs loaded;
        loaded.exposeTiles = chip.program(@"exposeTiles");
        loaded.measureTileNoise = chip.program(@"measureTileNoise");
        loaded.exposeBlocks = chip.program(@"exposeBlocks");
        loaded.addBlockSums = chip.program(@"addBlockSums");
        loaded.measureError = chip.program(@"measureError");
        loaded.rememberLight = chip.program(@"rememberLight");
        loaded.measureSampleSpread = chip.program(@"measureSampleSpread");
        loaded.planSamplesOfAreas = chip.program(@"planSamplesOfAreas");
        loaded.countBlocksWanted = chip.program(@"countBlocksWanted");
        loaded.listBlocksWanted = chip.program(@"listBlocksWanted");
        loaded.splitLight = chip.program(@"splitLight");
        loaded.smoothLight = chip.program(@"smoothLight");
        loaded.joinLight = chip.program(@"joinLight");
        loaded.averageLight = chip.program(@"averageLight");
        loaded.averageNearCells = chip.program(@"averageNearCells");
        loaded.averageFarCells = chip.program(@"averageFarCells");
        loaded.developPrint = chip.program(@"developPrint");
        loaded.intersectAll = chip.program(@"intersectAll");
        return loaded;
    }();
    return programs;
}

void dispatch(id<MTLComputeCommandEncoder> encoder, id<MTLComputePipelineState> program, MTLSize threads,
              MTLSize threadsPerGroup) {
    [encoder setComputePipelineState:program];
    [encoder dispatchThreads:threads threadsPerThreadgroup:threadsPerGroup];
}

GlowGrid glowGridOf(const View& view, uint cellPixels) {
    const uint across = (view.width + cellPixels - 1) / cellPixels;
    const uint down = (view.height + cellPixels - 1) / cellPixels;
    return {simd::make_uint2(across, down), cellPixels};
}

}

struct MetalExposure::Implementation {
    enum class Mode { FixedSamples, UntilTilesAreClean, UntilFilteredPictureIsClean };
    enum class Outcome { Finished, Stopped, ChipFailed };
    enum class FilterRound { GuidedByItself, GuidedByFirstRound };

    std::shared_ptr<const World> world;
    View view;
    Settings settings;
    Mode mode;
    double maxExposeMs = 0;

    Chip::ThingsOnChip things;
    std::optional<PictureMemory> memory;
    uint tilesAcross, tilesDown;

    std::vector<uint32_t> uncleanTiles;
    uint samplesDone = 0;
    uint samplesAfterPass = 0;
    size_t tilesTracedInPass = 0;

    int plannedRounds = 0;
    double samplesPlannedInRound = 0;
    int rowsListed = 0;
    uint blocksListed = 0;
    uint blocksTraced = 0;

    double samplesTraced = 0;
    double samplesInLight = -1;
    float worstNoise = 255;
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
    bool updateLight(double& ms);

private:
    uint maxSamplesInPasses() const;
    Outcome tracePass(uint samples, const std::atomic<bool>* stop);
    Outcome traceUncleanTiles(uint samples, const std::atomic<bool>* stop);
    double pixelsInUncleanTiles() const;
    bool updateUncleanTiles();

    Outcome tracePlannedRound(const std::atomic<bool>* stop);
    bool startPlannedRound();
    bool listNextRows();
    bool traceNextBlocks();
    void finishPlannedRound();
    bool compareWithLightBefore(bool planMoreSamples);

    std::vector<Chip::Work> lightFromSamples() const;
    Chip::Work splittingLight() const;
    void addSmoothing(FilterRound round, std::vector<Chip::Work>& works) const;
    Chip::Work smoothing(FilterRound round, int spacing, int from, int to) const;
    Chip::Work joiningLight() const;
    Chip::Work developing() const;

    bool tracePiece(double samples, const Chip::Work& work);
    bool run(const std::vector<Chip::Work>& works, double& ms) const;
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
    if (settings.samples > 0) {
        mode = Mode::FixedSamples;
    } else {
        mode = settings.raw ? Mode::UntilTilesAreClean : Mode::UntilFilteredPictureIsClean;
    }
    tilesAcross = (view.width + kTilePixels - 1) / kTilePixels;
    tilesDown = (view.height + kTilePixels - 1) / kTilePixels;
    programs();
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
    if (!chip.whyUnavailable().empty()) return chip.whyUnavailable();
    if (!things.structure) return "the graphics chip did not take in the arm's shapes";
    if (!memory) return "the graphics chip has no room for the picture";
    return "";
}

void MetalExposure::Implementation::startOver() {
    uncleanTiles.resize(static_cast<size_t>(tilesAcross) * tilesDown);
    std::iota(uncleanTiles.begin(), uncleanTiles.end(), 0u);
    samplesDone = 0;
    samplesAfterPass = 0;
    tilesTracedInPass = 0;
    plannedRounds = 0;
    rowsListed = view.height;
    blocksListed = 0;
    blocksTraced = 0;
    samplesTraced = 0;
    samplesInLight = -1;
    std::memset(memory->areas.contents, 0, memory->areas.length);
    std::memset(memory->lost.contents, 0, memory->lost.length);
}

void MetalExposure::Implementation::startOverOrGiveUp() {
    startOver();
    ++chipFailures;
    if (chipFailures < 2) return;
    failure = "the graphics chip gave up twice";
    done = true;
}

bool MetalExposure::Implementation::run(const std::vector<Chip::Work>& works, double& ms) const {
    Chip& chip = Chip::instance();
    std::vector<Chip::Piece> pieces;
    for (const Chip::Work& work : works) pieces.push_back(chip.start(work, Chip::PieceKind::Refined));
    bool allCompleted = true;
    for (const Chip::Piece& piece : pieces) {
        const bool completed = chip.finish(piece, ms);
        allCompleted = allCompleted && completed;
    }
    return allCompleted;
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
    shot.usesBlueNoise = settings.evenly;
    shot.log2SamplesPerBlock = log2SamplesPerBlock(settings);
    return shot;
}

SamplePlan MetalExposure::Implementation::samplePlan() const {
    SamplePlan plan;
    plan.width = view.width;
    plan.height = view.height;
    plan.areasAcross = (view.width + kAreaPixels - 1) / kAreaPixels;
    plan.areasDown = (view.height + kAreaPixels - 1) / kAreaPixels;
    plan.allowedErrorOutOf255 = settings.noise * kSafetyMarginOfAllowedNoise;
    plan.maxSamplesPerPixel = kMaxSamplesPlannedPerPixel;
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
    [encoder setBytes:&world->room length:sizeof(Room) atIndex:kRoomBuffer];
    [encoder setBuffer:Chip::instance().gloss() offset:0 atIndex:kGlossBuffer];
    [encoder setAccelerationStructure:things.structure atBufferIndex:kThingsBuffer];
    [encoder setBuffer:things.placements offset:0 atIndex:kPlacementsBuffer];
    [encoder setBuffer:things.meshes offset:0 atIndex:kMeshesBuffer];
    [encoder setBuffer:memory->lost offset:0 atIndex:kLostBuffer];
}

void MetalExposure::Implementation::bindPlan(id<MTLComputeCommandEncoder> encoder) const {
    const SamplePlan plan = samplePlan();
    [encoder setBytes:&plan length:sizeof plan atIndex:kSamplePlanBuffer];
    [encoder setBuffer:memory->pixels offset:0 atIndex:kPixelsBuffer];
    [encoder setBuffer:memory->counts offset:0 atIndex:kCountsBuffer];
    [encoder setTexture:memory->light atIndex:kLightTexture];
    [encoder setBuffer:memory->blocksWanted offset:0 atIndex:kBlocksWantedBuffer];
    [encoder setBuffer:memory->blocksInRow offset:0 atIndex:kBlocksInRowBuffer];
    [encoder setBuffer:memory->areas offset:0 atIndex:kAreasBuffer];
    [encoder setTexture:memory->matte[kFilteredTwice] atIndex:kMatteTexture];
    [encoder setTexture:memory->rest[kFilteredTwice] atIndex:kRestTexture];
    [encoder setTexture:memory->lightBefore atIndex:kLightBeforeTexture];
    [encoder setTexture:memory->shape atIndex:kSpreadTexture];
}

uint MetalExposure::Implementation::maxSamplesInPasses() const {
    switch (mode) {
        case Mode::FixedSamples: return settings.samples;
        case Mode::UntilTilesAreClean: return kMaxSamplesPerPixel;
        case Mode::UntilFilteredPictureIsClean: return kSamplesBeforePlanning;
    }
}

MetalExposure::Implementation::Outcome MetalExposure::Implementation::expose(uint samples,
                                                                             const std::atomic<bool>* stop) {
    return samplesDone < maxSamplesInPasses() ? tracePass(samples, stop) : tracePlannedRound(stop);
}

MetalExposure::Implementation::Outcome MetalExposure::Implementation::tracePass(uint samples,
                                                                                const std::atomic<bool>* stop) {
    const bool willPlan = mode == Mode::UntilFilteredPictureIsClean;
    const bool stopsForComparison = willPlan && samplesDone < kSamplesBeforeFirstComparison;
    if (tilesTracedInPass == 0) {
        const uint mostNow = stopsForComparison ? kSamplesBeforeFirstComparison : maxSamplesInPasses();
        samplesAfterPass = std::min(samplesDone + samples, mostNow);
    }
    const uint samplesInPass = samplesAfterPass - samplesDone;
    const Outcome outcome = traceUncleanTiles(samplesInPass, stop);
    if (outcome != Outcome::Finished) return outcome;
    samplesTraced += pixelsInUncleanTiles() * samplesInPass;
    samplesDone = samplesAfterPass;
    tilesTracedInPass = 0;
    if (willPlan) {
        const bool compares = samplesDone == kSamplesBeforeFirstComparison;
        return !compares || compareWithLightBefore(false) ? Outcome::Finished : Outcome::ChipFailed;
    }
    if (mode == Mode::UntilTilesAreClean && !updateUncleanTiles()) return Outcome::ChipFailed;
    done = uncleanTiles.empty() || samplesDone == maxSamplesInPasses();
    return Outcome::Finished;
}

MetalExposure::Implementation::Outcome MetalExposure::Implementation::traceUncleanTiles(
    uint samples, const std::atomic<bool>* stop) {
    std::copy(uncleanTiles.begin(), uncleanTiles.end(), static_cast<uint32_t*>(memory->tiles.contents));
    const double samplesPerTile = kTilePixels * kTilePixels * samples;
    while (tilesTracedInPass < uncleanTiles.size()) {
        if (stop && *stop) return Outcome::Stopped;
        const double tilesInPieceMs = Chip::instance().samplesPerMs() * kPieceMs / samplesPerTile;
        const size_t tiles =
            std::min(uncleanTiles.size() - tilesTracedInPass, static_cast<size_t>(std::max(1.0, tilesInPieceMs)));
        const bool traced = tracePiece(tiles * samplesPerTile, [&](id<MTLComputeCommandEncoder> encoder) {
            bindScene(encoder, shotOf(samplesDone, samples));
            [encoder setBuffer:memory->tiles offset:tilesTracedInPass * sizeof(uint32_t) atIndex:kTilesBuffer];
            [encoder setComputePipelineState:programs().exposeTiles];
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
        [encoder setComputePipelineState:programs().measureTileNoise];
        [encoder dispatchThreadgroups:MTLSizeMake(uncleanTiles.size(), 1, 1)
                threadsPerThreadgroup:MTLSizeMake(kTilePixels, kTilePixels, 1)];
    };
    if (!run({measuring}, times.samples)) return false;
    const auto* noise = static_cast<const float*>(memory->tileNoise.contents);
    if (samplesDone >= kMinSamplesToEstimateNoise) {
        const auto isClean = [&](uint tile) { return noise[tile] <= settings.noise; };
        uncleanTiles.erase(std::remove_if(uncleanTiles.begin(), uncleanTiles.end(), isClean), uncleanTiles.end());
    }
    worstNoise = 0;
    for (const uint tile : uncleanTiles) worstNoise = std::max(worstNoise, noise[tile]);
    return true;
}

MetalExposure::Implementation::Outcome MetalExposure::Implementation::tracePlannedRound(
    const std::atomic<bool>* stop) {
    const bool roundIsTraced = blocksTraced == blocksListed && rowsListed == view.height;
    if (roundIsTraced && !startPlannedRound()) return Outcome::ChipFailed;
    const auto started = std::chrono::steady_clock::now();
    while (blocksTraced < blocksListed || rowsListed < view.height) {
        if (stop && *stop) return Outcome::Stopped;
        const std::chrono::duration<double, std::milli> elapsed = std::chrono::steady_clock::now() - started;
        if (maxExposeMs > 0 && elapsed.count() > maxExposeMs) return Outcome::Stopped;
        if (blocksTraced == blocksListed && !listNextRows()) return Outcome::ChipFailed;
        if (blocksListed > 0 && !traceNextBlocks()) return Outcome::ChipFailed;
    }
    finishPlannedRound();
    return Outcome::Finished;
}

bool MetalExposure::Implementation::startPlannedRound() {
    if (!compareWithLightBefore(true)) return false;
    const auto* blocksInRow = static_cast<const uint32_t*>(memory->blocksInRow.contents);
    samplesPlannedInRound = std::accumulate(blocksInRow, blocksInRow + view.height, 0.0) * kSamplesPerBlock;
    rowsListed = 0;
    blocksListed = 0;
    blocksTraced = 0;
    return true;
}

bool MetalExposure::Implementation::compareWithLightBefore(bool planMoreSamples) {
    if (!updateLight(times.samples)) return false;
    std::memset(memory->blocksInRow.contents, 0, memory->blocksInRow.length);
    const auto comparing = [&](id<MTLComputeCommandEncoder> encoder) {
        const SamplePlan plan = samplePlan();
        const MTLSize areas = MTLSizeMake(plan.areasAcross, plan.areasDown, 1);
        const MTLSize areasPerGroup = MTLSizeMake(8, 4, 1);
        bindPlan(encoder);
        dispatch(encoder, programs().measureError, areas, areasPerGroup);
        dispatchPerPixel(encoder, programs().rememberLight);
        if (!planMoreSamples) return;
        dispatchPerPixel(encoder, programs().measureSampleSpread);
        dispatch(encoder, programs().planSamplesOfAreas, areas, areasPerGroup);
        dispatchPerPixel(encoder, programs().countBlocksWanted);
    };
    return run({comparing}, times.samples);
}

bool MetalExposure::Implementation::listNextRows() {
    const auto* blocksInRow = static_cast<const uint32_t*>(memory->blocksInRow.contents);
    const size_t mostBlocks = memory->blockList.length / sizeof(uint32_t);
    const int firstRow = rowsListed;
    blocksListed = 0;
    blocksTraced = 0;
    while (rowsListed < view.height && blocksListed + blocksInRow[rowsListed] <= mostBlocks) {
        blocksListed += blocksInRow[rowsListed];
        ++rowsListed;
    }
    if (blocksListed == 0) return true;
    *static_cast<uint32_t*>(memory->blockListLength.contents) = 0;
    const auto listing = [&](id<MTLComputeCommandEncoder> encoder) {
        bindPlan(encoder);
        [encoder setBuffer:memory->blockList offset:0 atIndex:kBlockListBuffer];
        [encoder setBuffer:memory->blockListLength offset:0 atIndex:kBlockListLengthBuffer];
        [encoder setBytes:&firstRow length:sizeof firstRow atIndex:kFirstRowBuffer];
        dispatch(encoder, programs().listBlocksWanted, MTLSizeMake(view.width, rowsListed - firstRow, 1),
                 MTLSizeMake(16, 16, 1));
    };
    return run({listing}, times.samples);
}

bool MetalExposure::Implementation::traceNextBlocks() {
    const double blocksInPieceMs = Chip::instance().samplesPerMs() * kPieceMs / kSamplesPerBlock;
    const uint mostInPiece = std::min(kMaxBlocksPerPiece, static_cast<uint>(std::max(64.0, blocksInPieceMs)));
    const uint blocks = std::min(blocksListed - blocksTraced, mostInPiece);
    const double samples = static_cast<double>(blocks) * kSamplesPerBlock;
    const bool traced = tracePiece(samples, [&](id<MTLComputeCommandEncoder> encoder) {
        bindScene(encoder, shotOf(0, 0));
        [encoder setBuffer:memory->blockList offset:blocksTraced * sizeof(uint32_t) atIndex:kBlockListBuffer];
        [encoder setBuffer:memory->blockSums offset:0 atIndex:kBlockSumsBuffer];
        dispatch(encoder, programs().exposeBlocks, MTLSizeMake(blocks, 1, 1), MTLSizeMake(64, 1, 1));
        dispatch(encoder, programs().addBlockSums, MTLSizeMake(blocks, 1, 1), MTLSizeMake(64, 1, 1));
    });
    if (!traced) return false;
    blocksTraced += blocks;
    samplesTraced += samples;
    return true;
}

void MetalExposure::Implementation::finishPlannedRound() {
    const bool plannedTooFewToSee = samplesPlannedInRound * 100 < samplesTraced;
    const auto* areas = static_cast<const Area*>(memory->areas.contents);
    float worstSquaredError = 0;
    for (size_t i = 0; i < memory->areas.length / sizeof(Area); ++i) {
        worstSquaredError = std::max(worstSquaredError, areas[i].squaredErrorOverAllowed);
    }
    worstNoise = plannedTooFewToSee ? settings.noise : settings.noise * std::sqrt(worstSquaredError);
    ++plannedRounds;
    done = plannedTooFewToSee || plannedRounds >= kMaxPlannedRounds;
}

bool MetalExposure::Implementation::updateLight(double& ms) {
    if (samplesInLight == samplesTraced) return true;
    const bool completed = run(lightFromSamples(), ms);
    samplesInLight = completed ? samplesTraced : -1;
    return completed;
}

std::vector<Chip::Work> MetalExposure::Implementation::lightFromSamples() const {
    if (settings.raw) {
        return {[this](id<MTLComputeCommandEncoder> encoder) {
            bindSampleSums(encoder, shotOf(0, 0));
            [encoder setTexture:memory->light atIndex:kLightTexture];
            dispatchPerPixel(encoder, programs().averageLight);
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
    const std::vector<int> spacings = isFirst ? std::vector<int>{1, 2, 4, 8, 16} : std::vector<int>{16, 8, 4, 2, 1};
    const int result = isFirst ? kFilteredOnce : kFilteredTwice;
    int from = kUnfiltered;
    for (const int spacing : spacings) {
        const int to = from == kUnfiltered ? result : kUnfiltered;
        works.push_back(smoothing(round, spacing, from, to));
        from = to;
    }
}

Chip::Work MetalExposure::Implementation::splittingLight() const {
    return [this](id<MTLComputeCommandEncoder> encoder) {
        bindSampleSums(encoder, shotOf(0, 0));
        [encoder setTexture:memory->matte[kUnfiltered] atIndex:kMatteOutTexture];
        [encoder setTexture:memory->rest[kUnfiltered] atIndex:kRestOutTexture];
        [encoder setTexture:memory->shape atIndex:kShapeTexture];
        dispatchPerPixel(encoder, programs().splitLight);
    };
}

Chip::Work MetalExposure::Implementation::smoothing(FilterRound round, int spacing, int from, int to) const {
    return [=](id<MTLComputeCommandEncoder> encoder) {
        const bool isFirst = round == FilterRound::GuidedByItself;
        const int guide = isFirst ? from : kFilteredOnce;
        FilterStep step;
        step.width = view.width;
        step.height = view.height;
        step.spacing = spacing;
        step.allowedNoiseMultiples = isFirst ? 3.0f : 4.0f;
        step.shiftsNeighboursRandomly = !isFirst && spacing > 1;
        [encoder setBytes:&view length:sizeof view atIndex:kViewBuffer];
        [encoder setBytes:&step length:sizeof step atIndex:kFilterStepBuffer];
        [encoder setTexture:memory->matte[from] atIndex:kMatteTexture];
        [encoder setTexture:memory->rest[from] atIndex:kRestTexture];
        [encoder setTexture:memory->shape atIndex:kShapeTexture];
        [encoder setTexture:memory->matte[to] atIndex:kMatteOutTexture];
        [encoder setTexture:memory->rest[to] atIndex:kRestOutTexture];
        [encoder setTexture:memory->matte[guide] atIndex:kMatteGuideTexture];
        [encoder setTexture:memory->rest[guide] atIndex:kRestGuideTexture];
        dispatchPerPixel(encoder, programs().smoothLight);
    };
}

Chip::Work MetalExposure::Implementation::joiningLight() const {
    return [this](id<MTLComputeCommandEncoder> encoder) {
        bindSampleSums(encoder, shotOf(0, 0));
        [encoder setTexture:memory->light atIndex:kLightTexture];
        [encoder setTexture:memory->matte[kFilteredTwice] atIndex:kMatteTexture];
        [encoder setTexture:memory->rest[kFilteredTwice] atIndex:kRestTexture];
        dispatchPerPixel(encoder, programs().joinLight);
    };
}

Chip::Work MetalExposure::Implementation::developing() const {
    return [this](id<MTLComputeCommandEncoder> encoder) {
        const uint nearCellPixels = nearGlowCellPixels(view.width, view.height);
        const GlowGrid nearGrid = glowGridOf(view, nearCellPixels);
        const GlowGrid farGrid = glowGridOf(view, nearCellPixels * kNearCellsPerFarCell);
        const MTLSize cellsPerGroup = MTLSizeMake(8, 4, 1);
        [encoder setTexture:memory->light atIndex:kLightTexture];
        [encoder setBytes:&nearGrid length:sizeof nearGrid atIndex:kNearGridBuffer];
        [encoder setBuffer:memory->nearGlow offset:0 atIndex:kNearGlowBuffer];
        [encoder setBytes:&farGrid length:sizeof farGrid atIndex:kFarGridBuffer];
        [encoder setBuffer:memory->farGlow offset:0 atIndex:kFarGlowBuffer];
        [encoder setBuffer:memory->print offset:0 atIndex:kPrintBuffer];
        dispatch(encoder, programs().averageNearCells, MTLSizeMake(nearGrid.cells.x, nearGrid.cells.y, 1),
                 cellsPerGroup);
        dispatch(encoder, programs().averageFarCells, MTLSizeMake(farGrid.cells.x, farGrid.cells.y, 1), cellsPerGroup);
        dispatchPerPixel(encoder, programs().developPrint);
    };
}

bool MetalExposure::Implementation::makePrint() {
    if (!failure.empty()) return false;
    for (int attempt = 0; attempt < 2; ++attempt) {
        times.filter = 0;
        times.develop = 0;
        if (updateLight(times.filter) && run({developing()}, times.develop)) return true;
    }
    failure = "the graphics chip gave up twice";
    done = true;
    return false;
}

bool MetalExposure::available(std::string* why) {
    programs();
    const std::string& reason = Chip::instance().whyUnavailable();
    if (why) *why = reason;
    return reason.empty();
}

void MetalExposure::prepare(const World& world) { Chip::instance().addNewShapes(world); }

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
    Implementation& in = *implementation_;
    if (in.done) return false;
    @autoreleasepool {
        const Implementation::Outcome outcome = in.expose(static_cast<uint>(samples), stop);
        if (outcome == Implementation::Outcome::ChipFailed) in.startOverOrGiveUp();
    }
    return !in.done;
}

void MetalExposure::comeBackAfter(double ms) { implementation_->maxExposeMs = ms; }

bool MetalExposure::done() const { return implementation_->done; }

std::string MetalExposure::failure() const { return implementation_->failure; }

float MetalExposure::noise() const { return implementation_->worstNoise; }

MetalExposure::Times MetalExposure::times() const { return implementation_->times; }

double MetalExposure::samplesPerPixel() const {
    const View& view = implementation_->view;
    return implementation_->samplesTraced / (static_cast<double>(view.width) * view.height);
}

long long MetalExposure::lost() const {
    if (!implementation_->memory) return 0;
    const auto* lost = static_cast<const uint32_t*>(implementation_->memory->lost.contents);
    return std::accumulate(lost, lost + kLostCounters, 0LL);
}

Picture MetalExposure::picture() const {
    Implementation& in = *implementation_;
    const size_t pixels = static_cast<size_t>(in.view.width) * in.view.height;
    Picture picture{in.view.width, in.view.height, std::vector<float3>(pixels)};
    @autoreleasepool {
        double ms = 0;
        if (!in.memory || (!in.updateLight(ms) && !in.updateLight(ms))) return picture;
        Chip& chip = Chip::instance();
        id<MTLBuffer> copy = chip.newBuffer(pixels * sizeof(float4));
        id<MTLCommandBuffer> commands = [chip.queue() commandBuffer];
        id<MTLBlitCommandEncoder> encoder = [commands blitCommandEncoder];
        [encoder copyFromTexture:in.memory->light
                         sourceSlice:0
                         sourceLevel:0
                        sourceOrigin:MTLOriginMake(0, 0, 0)
                          sourceSize:MTLSizeMake(in.view.width, in.view.height, 1)
                            toBuffer:copy
                   destinationOffset:0
              destinationBytesPerRow:in.view.width * sizeof(float4)
            destinationBytesPerImage:0];
        [encoder endEncoding];
        [commands commit];
        [commands waitUntilCompleted];
        const auto* light = static_cast<const float4*>(copy.contents);
        for (size_t i = 0; i < pixels; ++i) picture.light[i] = light[i].xyz;
    }
    return picture;
}

std::vector<unsigned char> MetalExposure::print() {
    @autoreleasepool {
        if (!implementation_->makePrint()) return {};
    }
    const id<MTLBuffer> print = implementation_->memory->print;
    const auto* bytes = static_cast<const unsigned char*>(print.contents);
    return std::vector<unsigned char>(bytes, bytes + print.length);
}

bool MetalExposure::print(std::vector<unsigned char>& forScreen) {
    @autoreleasepool {
        if (!implementation_->makePrint()) return false;
    }
    const View& view = implementation_->view;
    const size_t pixels = static_cast<size_t>(view.width) * view.height;
    forScreen.resize(pixels * 4);
    const auto* rgb = static_cast<const unsigned char*>(implementation_->memory->print.contents);
    unsigned char* bgra = forScreen.data();
    for (size_t i = 0; i < pixels; ++i) {
        bgra[0] = rgb[2];
        bgra[1] = rgb[1];
        bgra[2] = rgb[0];
        bgra[3] = 255;
        rgb += 3;
        bgra += 4;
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
            hit.away = answer.thing < 0 ? kFar : answer.distance;
            hits[i].blocked = answer.blocked;
        }
    }
    return hits;
}

}
