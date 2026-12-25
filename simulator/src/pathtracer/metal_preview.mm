#include "metal_preview.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <deque>
#include <iterator>

#include "picture_memory.h"

namespace pathtracer {

namespace {

const uint kSamples = 2;
const int kMinNearCellPixels = 2;
const int kMinFarCellPixels = kMinNearCellPixels * kNearCellsPerFarCell;
const float kMaxHistoryFrames = 16;
const double kPieceMs = 4;
const double kChipFallsAsleepAfterMs = 100;
const double kScales[] = {1,    0.9,  0.8,  0.71, 0.63, 0.56, 0.5,  0.44, 0.39,
                          0.35, 0.31, 0.27, 0.24, 0.21, 0.18, 0.15, 0.12, 0.1};
const int kSmallestScaleIndex = static_cast<int>(std::size(kScales)) - 1;

struct Programs {
    id<MTLComputePipelineState> surfaces, expose, guide, reuseLight, smooth, join;
    id<MTLComputePipelineState> averageNearCells, averageFarCells, develop;
};

struct ReusableTextures {
    SplitLight light;
    id<MTLTexture> surfaces, guide, historyFrames;
    simd::uint2 size{0, 0}, tracedFinePixel{0, 0};
};

struct PreviewMemory {
    int maxTracedWidth = 0, maxTracedHeight = 0;
    id<MTLTexture> fineSurfaces, matteColor;
    SplitLight exposedThenSmoothed, smoothed;
    id<MTLTexture> guide, roughGuideThenLight;
    ReusableTextures reusableOfLastPicture, reusableOfNextPicture;
    id<MTLBuffer> nearBloom, farBloom, print;
};

struct RenderedPicture {
    int fineWidth = 0, fineHeight = 0;
    std::shared_ptr<PreviewMemory> memory;
    std::shared_ptr<const World> world;
    View view;
    id<MTLBuffer> placements;
};

double nowMs() {
    return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

class PreviewSize {
public:
    double scaleForMoving(double viewPixels, double budgetMs);
    double scaleForStandingStill(double viewPixels, double budgetMs) const;
    void learnCost(double startedMs, double pixels);
    void finished() { lastFinishedMs_ = nowMs(); }
    double msPerPixel() const { return msPerPixel_; }

private:
    int firstScaleIndexWithin(int firstIndex, double viewPixels, double budgetMs) const;
    double expectedMs(int scaleIndex, double viewPixels) const {
        return kScales[scaleIndex] * kScales[scaleIndex] * viewPixels * msPerPixel_;
    }

    double msPerPixel_ = 6e-6;
    double lastFinishedMs_ = 0;
    int scaleIndex_ = kSmallestScaleIndex;
    int picturesWithTimeForLarger_ = 0;
};

int PreviewSize::firstScaleIndexWithin(int firstIndex, double viewPixels, double budgetMs) const {
    int index = std::min(firstIndex, kSmallestScaleIndex);
    while (index < kSmallestScaleIndex && expectedMs(index, viewPixels) > budgetMs) ++index;
    return index;
}

double PreviewSize::scaleForMoving(double viewPixels, double budgetMs) {
    const int kPicturesBeforeGrowing = 12;
    const bool chipFellAsleep = nowMs() - lastFinishedMs_ > kChipFallsAsleepAfterMs;
    if (chipFellAsleep) {
        scaleIndex_ = firstScaleIndexWithin(0, viewPixels, budgetMs);
        picturesWithTimeForLarger_ = 0;
    } else if (expectedMs(scaleIndex_, viewPixels) > 1.12 * budgetMs) {
        scaleIndex_ = firstScaleIndexWithin(scaleIndex_ + 1, viewPixels, 1.4 * budgetMs);
        picturesWithTimeForLarger_ = 0;
    } else if (scaleIndex_ > 0 && expectedMs(scaleIndex_ - 1, viewPixels) < 0.88 * budgetMs) {
        ++picturesWithTimeForLarger_;
    } else {
        picturesWithTimeForLarger_ = 0;
    }
    if (picturesWithTimeForLarger_ == kPicturesBeforeGrowing) {
        --scaleIndex_;
        picturesWithTimeForLarger_ = 0;
    }
    return kScales[scaleIndex_];
}

double PreviewSize::scaleForStandingStill(double viewPixels, double budgetMs) const {
    return std::min(1.0, std::sqrt(budgetMs / (viewPixels * msPerPixel_)));
}

void PreviewSize::learnCost(double startedMs, double pixels) {
    const bool chipHadToWakeUp = startedMs - lastFinishedMs_ >= kChipFallsAsleepAfterMs;
    if (chipHadToWakeUp) return;
    const double cost = (nowMs() - startedMs) / pixels;
    msPerPixel_ += 0.3 * (std::min(cost, 2 * msPerPixel_) - msPerPixel_);
}

std::shared_ptr<PreviewMemory> allocate(int maxTracedWidth, int maxTracedHeight) {
    Chip& chip = Chip::instance();
    auto memory = std::make_shared<PreviewMemory>();
    memory->maxTracedWidth = maxTracedWidth;
    memory->maxTracedHeight = maxTracedHeight;
    bool allAllocated = true;
    const auto texture = [&](MTLPixelFormat format, int finePixels = 1) {
        const id<MTLTexture> texture =
            chip.newPrivateTexture(format, maxTracedWidth * finePixels, maxTracedHeight * finePixels);
        allAllocated = allAllocated && texture;
        return texture;
    };
    const auto splitLight = [&] {
        return SplitLight{texture(MTLPixelFormatRGBA16Float), texture(MTLPixelFormatRGBA16Float)};
    };
    memory->fineSurfaces = texture(MTLPixelFormatRG32Uint, 2);
    memory->matteColor = texture(MTLPixelFormatRGBA16Float, 2);
    memory->guide = texture(MTLPixelFormatRGBA16Float);
    memory->roughGuideThenLight = texture(MTLPixelFormatRGBA16Float);
    memory->exposedThenSmoothed = splitLight();
    memory->smoothed = splitLight();
    for (ReusableTextures* reusable : {&memory->reusableOfLastPicture, &memory->reusableOfNextPicture}) {
        reusable->light = splitLight();
        reusable->guide = texture(MTLPixelFormatRGBA16Float);
        reusable->surfaces = texture(MTLPixelFormatRG32Uint);
        reusable->historyFrames = texture(MTLPixelFormatRG16Float);
    }
    const size_t nearCells = cellsToCover(maxTracedWidth, maxTracedHeight, kMinNearCellPixels);
    const size_t farCells = cellsToCover(maxTracedWidth, maxTracedHeight, kMinFarCellPixels);
    const size_t finePixels = static_cast<size_t>(maxTracedWidth) * maxTracedHeight * 4;
    memory->nearBloom = chip.newBuffer(nearCells * sizeof(float4), MTLResourceStorageModePrivate);
    memory->farBloom = chip.newBuffer(farCells * sizeof(float4), MTLResourceStorageModePrivate);
    memory->print = chip.newBuffer(finePixels * 4);
    if (!allAllocated || !memory->nearBloom || !memory->farBloom || !memory->print) return nullptr;
    return memory;
}

class PreviewPasses {
public:
    PreviewPasses(const Programs& programs, const World& world, const View& view, const Settings& settings,
                  double scale, uint picturesRendered, std::shared_ptr<PreviewMemory> memory,
                  const RenderedPicture& last);

    std::vector<Chip::Work> all(double msPerPixel) const;
    const Chip::ThingsOnChip& things() const { return things_; }
    int tracedWidth() const { return tracedWidth_; }
    int tracedHeight() const { return tracedHeight_; }

private:
    Chip::Work findingSurfaces() const;
    Chip::Work exposing(uint firstRow, uint rows) const;
    Chip::Work reusingLight() const;
    Chip::Work smoothing(int spacing, const SplitLight& from, const SplitLight& to) const;
    Chip::Work developing(const SplitLight& smoothedLight) const;
    void bind(id<MTLComputeCommandEncoder> encoder, const Preview& preview) const;
    void bindScene(id<MTLComputeCommandEncoder> encoder) const;

    const Programs& programs_;
    const World& world_;
    const View& view_;
    const double scale_;
    const uint tracedWidth_, tracedHeight_;
    const std::shared_ptr<PreviewMemory> memory_;
    const Chip::ThingsOnChip things_;
    ReusableTextures now_, before_;
    View viewBefore_;
    id<MTLBuffer> placementsBefore_;
    Preview preview_;
};

void dispatch(id<MTLComputeCommandEncoder> encoder, id<MTLComputePipelineState> program, uint across, uint down) {
    [encoder setComputePipelineState:program];
    [encoder dispatchThreads:MTLSizeMake(across, down, 1) threadsPerThreadgroup:MTLSizeMake(8, 8, 1)];
}

PreviewPasses::PreviewPasses(const Programs& programs, const World& world, const View& view, const Settings& settings,
                             double scale, uint picturesRendered, std::shared_ptr<PreviewMemory> memory,
                             const RenderedPicture& last)
    : programs_(programs),
      world_(world),
      view_(view),
      scale_(scale),
      tracedWidth_(std::max(1, static_cast<int>(view.width * scale / 2))),
      tracedHeight_(std::max(1, static_cast<int>(view.height * scale / 2))),
      memory_(std::move(memory)),
      things_(Chip::instance().arrange(world)) {
    const simd::uint2 kFinePixelsInTurn[] = {{0, 0}, {1, 1}, {1, 0}, {0, 1}};
    ReusableTextures& reusable = memory_->reusableOfNextPicture;
    reusable.tracedFinePixel = kFinePixelsInTurn[picturesRendered % 4];
    reusable.size = simd::make_uint2(tracedWidth_, tracedHeight_);
    now_ = reusable;
    const bool reusesLast = last.memory && last.world && last.world->thingCount() == world.thingCount();
    before_ = last.memory ? last.memory->reusableOfLastPicture : reusable;
    viewBefore_ = reusesLast ? last.view : view;
    placementsBefore_ = reusesLast ? last.placements : things_.placements;

    preview_.width = tracedWidth_;
    preview_.height = tracedHeight_;
    preview_.sizeBefore = before_.size;
    preview_.tracedFinePixel = now_.tracedFinePixel;
    preview_.tracedFinePixelBefore = before_.tracedFinePixel;
    preview_.firstRow = 0;
    preview_.firstSample = picturesRendered * kSamples;
    preview_.samples = kSamples;
    preview_.seed = settings.seed;
    preview_.mostBounces = settings.mostBounces;
    preview_.hasPictureBefore = reusesLast;
    preview_.maxHistoryFrames = kMaxHistoryFrames;
}

void PreviewPasses::bind(id<MTLComputeCommandEncoder> encoder, const Preview& preview) const {
    [encoder setBytes:&preview length:sizeof preview atIndex:kPreviewBuffer];
    [encoder setBytes:&view_ length:sizeof view_ atIndex:kViewBuffer];
}

void PreviewPasses::bindScene(id<MTLComputeCommandEncoder> encoder) const {
    [encoder setBytes:&world_.room length:sizeof(Room) atIndex:kRoomBuffer];
    [encoder setBuffer:Chip::instance().coatReflectance() offset:0 atIndex:kCoatReflectanceBuffer];
    [encoder setAccelerationStructure:things_.structure atBufferIndex:kThingsBuffer];
    [encoder setBuffer:things_.placements offset:0 atIndex:kPlacementsBuffer];
    [encoder setBuffer:things_.meshes offset:0 atIndex:kMeshesBuffer];
}

std::vector<Chip::Work> PreviewPasses::all(double msPerPixel) const {
    std::vector<Chip::Work> works = {findingSurfaces()};
    const double kExposingShare = 0.6;
    const double exposingMs = kExposingShare * 4 * tracedWidth_ * tracedHeight_ * msPerPixel;
    const uint pieces = std::max(1.0, std::ceil(exposingMs / kPieceMs));
    const uint rowsInPiece = (tracedHeight_ / pieces + 8) / 8 * 8;
    for (uint row = 0; row < tracedHeight_; row += rowsInPiece) {
        works.push_back(exposing(row, std::min(rowsInPiece, tracedHeight_ - row)));
    }
    works.push_back(reusingLight());
    SplitLight from = now_.light;
    SplitLight to = memory_->exposedThenSmoothed;
    SplitLight nextTarget = memory_->smoothed;
    for (const int spacing : {16, 8, 4, 2, 1}) {
        works.push_back(smoothing(spacing, from, to));
        from = to;
        std::swap(to, nextTarget);
    }
    const SplitLight& smoothedLight = from;
    works.push_back(developing(smoothedLight));
    return works;
}

Chip::Work PreviewPasses::findingSurfaces() const {
    return [this](id<MTLComputeCommandEncoder> encoder) {
        bind(encoder, preview_);
        bindScene(encoder);
        [encoder setTexture:now_.surfaces atIndex:kSurfacesTexture];
        [encoder setTexture:memory_->fineSurfaces atIndex:kFineSurfacesTexture];
        [encoder setTexture:memory_->matteColor atIndex:kMatteColorTexture];
        dispatch(encoder, programs_.surfaces, 2 * tracedWidth_, 2 * tracedHeight_);
    };
}

Chip::Work PreviewPasses::exposing(uint firstRow, uint rows) const {
    return [this, firstRow, rows](id<MTLComputeCommandEncoder> encoder) {
        Preview preview = preview_;
        preview.firstRow = firstRow;
        bind(encoder, preview);
        bindScene(encoder);
        [encoder setTexture:memory_->exposedThenSmoothed.matteAndNoise atIndex:kMatteLightOutTexture];
        [encoder setTexture:memory_->exposedThenSmoothed.restAndNoise atIndex:kRestOutTexture];
        dispatch(encoder, programs_.expose, tracedWidth_, rows);
    };
}

Chip::Work PreviewPasses::reusingLight() const {
    return [this](id<MTLComputeCommandEncoder> encoder) {
        bind(encoder, preview_);
        [encoder setTexture:now_.surfaces atIndex:kSurfacesTexture];
        [encoder setTexture:memory_->exposedThenSmoothed.matteAndNoise atIndex:kMatteLightTexture];
        [encoder setTexture:memory_->exposedThenSmoothed.restAndNoise atIndex:kRestTexture];
        const int nearSpacing = 1;
        [encoder setBytes:&nearSpacing length:sizeof nearSpacing atIndex:kSpacingBuffer];
        [encoder setTexture:memory_->guide atIndex:kGuideTexture];
        [encoder setTexture:memory_->roughGuideThenLight atIndex:kGuideOutTexture];
        dispatch(encoder, programs_.guide, tracedWidth_, tracedHeight_);
        const int wideSpacing = 2;
        [encoder setBytes:&wideSpacing length:sizeof wideSpacing atIndex:kSpacingBuffer];
        [encoder setTexture:memory_->roughGuideThenLight atIndex:kGuideTexture];
        [encoder setTexture:memory_->guide atIndex:kGuideOutTexture];
        dispatch(encoder, programs_.guide, tracedWidth_, tracedHeight_);

        [encoder setBuffer:things_.placements offset:0 atIndex:kPlacementsBuffer];
        [encoder setBytes:&viewBefore_ length:sizeof viewBefore_ atIndex:kViewBeforeBuffer];
        [encoder setBuffer:placementsBefore_ offset:0 atIndex:kPlacementsBeforeBuffer];
        [encoder setTexture:memory_->guide atIndex:kGuideTexture];
        [encoder setTexture:now_.guide atIndex:kGuideOutTexture];
        [encoder setTexture:now_.light.matteAndNoise atIndex:kMatteLightOutTexture];
        [encoder setTexture:now_.light.restAndNoise atIndex:kRestOutTexture];
        [encoder setTexture:now_.historyFrames atIndex:kHistoryFramesOutTexture];
        [encoder setTexture:before_.light.matteAndNoise atIndex:kMatteLightBeforeTexture];
        [encoder setTexture:before_.light.restAndNoise atIndex:kRestBeforeTexture];
        [encoder setTexture:before_.surfaces atIndex:kSurfacesBeforeTexture];
        [encoder setTexture:before_.guide atIndex:kGuideBeforeTexture];
        [encoder setTexture:before_.historyFrames atIndex:kHistoryFramesBeforeTexture];
        dispatch(encoder, programs_.reuseLight, tracedWidth_, tracedHeight_);
    };
}

Chip::Work PreviewPasses::smoothing(int spacing, const SplitLight& from, const SplitLight& to) const {
    return [=](id<MTLComputeCommandEncoder> encoder) {
        bind(encoder, preview_);
        [encoder setBytes:&spacing length:sizeof spacing atIndex:kSpacingBuffer];
        [encoder setTexture:now_.surfaces atIndex:kSurfacesTexture];
        [encoder setTexture:from.matteAndNoise atIndex:kMatteLightTexture];
        [encoder setTexture:from.restAndNoise atIndex:kRestTexture];
        [encoder setTexture:now_.guide atIndex:kGuideTexture];
        [encoder setTexture:to.matteAndNoise atIndex:kMatteLightOutTexture];
        [encoder setTexture:to.restAndNoise atIndex:kRestOutTexture];
        dispatch(encoder, programs_.smooth, tracedWidth_, tracedHeight_);
    };
}

Chip::Work PreviewPasses::developing(const SplitLight& smoothedLight) const {
    return [=](id<MTLComputeCommandEncoder> encoder) {
        const double nearCell = nearBloomCellPixels(view_.width, view_.height) * scale_ / 2;
        const int nearCellPixels = std::max(kMinNearCellPixels, static_cast<int>(std::lround(nearCell)));
        const BloomGrid nearGrid = bloomGridOver(tracedWidth_, tracedHeight_, nearCellPixels);
        const BloomGrid farGrid = bloomGridOver(tracedWidth_, tracedHeight_, nearCellPixels * kNearCellsPerFarCell);
        bind(encoder, preview_);
        [encoder setTexture:now_.surfaces atIndex:kSurfacesTexture];
        [encoder setTexture:smoothedLight.matteAndNoise atIndex:kMatteLightTexture];
        [encoder setTexture:smoothedLight.restAndNoise atIndex:kRestTexture];
        [encoder setTexture:memory_->matteColor atIndex:kMatteColorTexture];
        [encoder setTexture:memory_->fineSurfaces atIndex:kFineSurfacesTexture];
        [encoder setTexture:memory_->roughGuideThenLight atIndex:kLightTexture];
        [encoder setBytes:&nearGrid length:sizeof nearGrid atIndex:kNearGridBuffer];
        [encoder setBuffer:memory_->nearBloom offset:0 atIndex:kNearBloomBuffer];
        [encoder setBytes:&farGrid length:sizeof farGrid atIndex:kFarGridBuffer];
        [encoder setBuffer:memory_->farBloom offset:0 atIndex:kFarBloomBuffer];
        [encoder setBuffer:memory_->print offset:0 atIndex:kPrintBuffer];
        dispatch(encoder, programs_.join, tracedWidth_, tracedHeight_);
        dispatch(encoder, programs_.averageNearCells, nearGrid.cells.x, nearGrid.cells.y);
        dispatch(encoder, programs_.averageFarCells, farGrid.cells.x, farGrid.cells.y);
        dispatch(encoder, programs_.develop, 2 * tracedWidth_, 2 * tracedHeight_);
    };
}

enum class Outcome { Rendered, Stopped, ChipFailed };

Outcome runAllAtOnce(const std::vector<Chip::Work>& works) {
    double ms = 0;
    const bool allCompleted = Chip::instance().runAll(works, Chip::PieceKind::Preview, ms);
    return allCompleted ? Outcome::Rendered : Outcome::ChipFailed;
}

Outcome runTwoAtATime(const std::vector<Chip::Work>& works, const std::atomic<bool>* stop) {
    Chip& chip = Chip::instance();
    std::deque<Chip::Piece> running;
    double ms = 0;
    bool allCompleted = true;
    const auto finishOldest = [&] {
        const bool completed = chip.finish(running.front(), ms);
        allCompleted = allCompleted && completed;
        running.pop_front();
    };
    bool stopped = false;
    for (const Chip::Work& work : works) {
        if (running.size() == 2) finishOldest();
        stopped = stop && *stop;
        if (stopped || !allCompleted) break;
        running.push_back(chip.start(work, Chip::PieceKind::Preview));
    }
    while (!running.empty()) finishOldest();
    if (!allCompleted) return Outcome::ChipFailed;
    return stopped ? Outcome::Stopped : Outcome::Rendered;
}

}

struct MetalPreview::Implementation {
    Programs programs;
    PreviewSize size;
    RenderedPicture last;
    uint picturesRendered = 0;
    std::string failure;

    std::shared_ptr<PreviewMemory> memoryFor(const View& view) const;
    Outcome attempt(const std::shared_ptr<const World>& world, const View& view, const Settings& settings,
                    double scale, PreviewKind kind, const std::atomic<bool>* stop);
};

std::shared_ptr<PreviewMemory> MetalPreview::Implementation::memoryFor(const View& view) const {
    const int width = (view.width + 1) / 2;
    const int height = (view.height + 1) / 2;
    const PreviewMemory* const known = last.memory.get();
    if (known && known->maxTracedWidth == width && known->maxTracedHeight == height) return last.memory;
    return allocate(width, height);
}

Outcome MetalPreview::Implementation::attempt(const std::shared_ptr<const World>& world, const View& view,
                                              const Settings& settings, double scale, PreviewKind kind,
                                              const std::atomic<bool>* stop) {
    const double startedMs = nowMs();
    const std::shared_ptr<PreviewMemory> memory = memoryFor(view);
    const std::string& whyUnavailable = Chip::instance().whyUnavailable();
    if (!whyUnavailable.empty() || !memory) {
        failure = whyUnavailable.empty() ? "the graphics chip has no room for the picture" : whyUnavailable;
        return Outcome::ChipFailed;
    }
    const PreviewPasses passes(programs, *world, view, settings, scale, picturesRendered, memory, last);
    const Chip::ThingsOnChip& things = passes.things();
    if (!things.structure) return Outcome::ChipFailed;
    ++picturesRendered;
    const std::vector<Chip::Work> works = passes.all(size.msPerPixel());
    const bool isMoving = kind == PreviewKind::WhileMoving;
    const Outcome outcome = isMoving ? runAllAtOnce(works) : runTwoAtATime(works, stop);
    [things.buildCommands waitUntilCompleted];
    if (things.buildCommands.status != MTLCommandBufferStatusCompleted) return Outcome::ChipFailed;
    if (outcome != Outcome::Rendered) return outcome;

    if (isMoving) size.learnCost(startedMs, 4.0 * passes.tracedWidth() * passes.tracedHeight());
    size.finished();
    std::swap(memory->reusableOfLastPicture, memory->reusableOfNextPicture);
    last.fineWidth = 2 * passes.tracedWidth();
    last.fineHeight = 2 * passes.tracedHeight();
    last.memory = memory;
    last.world = world;
    last.view = view;
    last.placements = things.placements;
    return Outcome::Rendered;
}

MetalPreview::MetalPreview() : implementation_(std::make_unique<Implementation>()) {
    @autoreleasepool {
        Chip& chip = Chip::instance();
        Programs& programs = implementation_->programs;
        programs.surfaces = chip.program(@"previewSurfaces");
        programs.expose = chip.program(@"previewExpose");
        programs.guide = chip.program(@"previewGuide");
        programs.reuseLight = chip.program(@"previewReuseLight");
        programs.smooth = chip.program(@"previewSmooth");
        programs.join = chip.program(@"previewJoin");
        programs.averageNearCells = chip.program(@"previewAverageNearCells");
        programs.averageFarCells = chip.program(@"averageFarCells");
        programs.develop = chip.program(@"previewDevelop");
    }
}

MetalPreview::~MetalPreview() = default;

bool MetalPreview::render(const std::shared_ptr<const World>& world, const View& view, const Settings& settings,
                          double budgetMs, PreviewKind kind, const std::atomic<bool>* stop) {
    @autoreleasepool {
        implementation_->failure.clear();
        const double viewPixels = static_cast<double>(view.width) * view.height;
        PreviewSize& size = implementation_->size;
        const double scale = kind == PreviewKind::WhileMoving ? size.scaleForMoving(viewPixels, budgetMs)
                                                              : size.scaleForStandingStill(viewPixels, budgetMs);
        for (int attempt = 0; attempt < kMaxAttempts; ++attempt) {
            const Outcome outcome = implementation_->attempt(world, view, settings, scale, kind, stop);
            if (outcome != Outcome::ChipFailed) return outcome == Outcome::Rendered;
        }
        if (implementation_->failure.empty()) implementation_->failure = kGaveUpOnAllAttempts;
    }
    return false;
}

void MetalPreview::releaseMemory() {
    @autoreleasepool {
        implementation_->last = {};
    }
}

const std::string& MetalPreview::failure() const { return implementation_->failure; }
int MetalPreview::width() const { return implementation_->last.fineWidth; }
int MetalPreview::height() const { return implementation_->last.fineHeight; }
double MetalPreview::tracedSamples() const { return kSamples * (width() / 2.0) * (height() / 2.0); }
const unsigned char* MetalPreview::bgra() const {
    return static_cast<const unsigned char*>(implementation_->last.memory->print.contents);
}

}
