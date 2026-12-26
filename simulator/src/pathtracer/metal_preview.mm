#include "metal_preview.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <deque>
#include <iterator>

#include "motion_scaler.h"
#include "picture_memory.h"

namespace pathtracer {

namespace {

const uint kSamples = 2;
const uint kJittersInTurn = 32;
const int kMinNearCellPixels = 4;
const int kMinFarCellPixels = kMinNearCellPixels * kNearCellsPerFarCell;
const float kMaxHistoryFrames = 16;
const double kMaxEnlargedPixels = 8 << 20;
const double kSmallestScaleEnlargedToTwice = 0.71;
const double kPieceMs = 4;
const double kChipFallsAsleepAfterMs = 100;
const double kScales[] = {1,    0.9,  0.8,  0.71, 0.63, 0.56, 0.5,  0.44, 0.39,
                          0.35, 0.31, 0.27, 0.24, 0.21, 0.18, 0.15, 0.12, 0.1};
const int kSmallestScaleIndex = static_cast<int>(std::size(kScales)) - 1;

struct Programs {
    id<MTLComputePipelineState> surfaces, expose, guide, reuseLight, smooth;
    id<MTLComputePipelineState> compose, traceSmallMetal, smoothSmallMetal, follow;
    id<MTLComputePipelineState> averageNearCells, averageFarCells, develop;
};

struct ReusableTextures {
    SplitLight light;
    id<MTLTexture> fineSurfaces, surfaces, guide, history;
    simd::uint2 size{0, 0}, tracedFinePixel{0, 0};
    simd::float2 jitter{0, 0};
};

struct PreviewMemory {
    int maxPrintWidth = 0, maxPrintHeight = 0;
    int enlargedPixelsAcrossPrintPixel = 1;
    int maxTracedWidth = 0, maxTracedHeight = 0;
    id<MTLTexture> matteColor, nearness;
    SplitLight exposedThenSmoothed, smoothed;
    id<MTLTexture> guide, roughGuide;
    id<MTLTexture> fineLight, fineDepth, fineMotion, fineForget, metalLightThenEnlarged;
    ReusableTextures reusableOfLastPicture, reusableOfNextPicture;
    id<MTLBuffer> nearBloom, farBloom, print;

    int enlargedWidth() const { return enlargedPixelsAcrossPrintPixel * maxPrintWidth; }
    int enlargedHeight() const { return enlargedPixelsAcrossPrintPixel * maxPrintHeight; }
};

struct RenderedPicture {
    int width = 0, height = 0;
    std::shared_ptr<PreviewMemory> memory;
    id<MTLFXTemporalScaler> scaler;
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

float halton(uint index, uint base) {
    float value = 0, digitWeight = 1;
    for (; index > 0; index /= base) {
        digitWeight /= base;
        value += digitWeight * (index % base);
    }
    return value;
}

simd::float2 jitterInFinePixels(uint picture) {
    const uint index = picture % kJittersInTurn + 1;
    return simd::make_float2(halton(index, 2), halton(index, 3)) - 0.5f;
}

id<MTLTexture> newTextureForScaler(int width, int height) {
    MTLTextureDescriptor* descriptor =
        [MTLTextureDescriptor texture2DDescriptorWithPixelFormat:MTLPixelFormatRGBA16Float
                                                           width:width
                                                          height:height
                                                       mipmapped:NO];
    descriptor.usage = MTLTextureUsageShaderRead | MTLTextureUsageShaderWrite | MTLTextureUsageRenderTarget;
    descriptor.storageMode = MTLStorageModePrivate;
    return [Chip::instance().device() newTextureWithDescriptor:descriptor];
}

simd::int2 maxPrintSize(const View& view) {
    const double viewPixels = static_cast<double>(view.width) * view.height;
    const double scale = std::min(1.0, std::sqrt(kMaxEnlargedPixels / viewPixels));
    return simd::make_int2(std::max(2, static_cast<int>(view.width * scale)),
                           std::max(2, static_cast<int>(view.height * scale)));
}

// On screens with coarse pixels the enlarged picture is made twice as wide and shrunk again. That keeps more detail.
bool isEnlargedToTwice(int maxPrintWidth, int maxPrintHeight) {
    return 4.0 * maxPrintWidth * maxPrintHeight <= kMaxEnlargedPixels;
}

std::shared_ptr<PreviewMemory> allocate(int maxPrintWidth, int maxPrintHeight) {
    Chip& chip = Chip::instance();
    auto memory = std::make_shared<PreviewMemory>();
    const int maxTracedWidth = maxPrintWidth / 2;
    const int maxTracedHeight = maxPrintHeight / 2;
    memory->maxPrintWidth = maxPrintWidth;
    memory->maxPrintHeight = maxPrintHeight;
    memory->enlargedPixelsAcrossPrintPixel = isEnlargedToTwice(maxPrintWidth, maxPrintHeight) ? 2 : 1;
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
    memory->matteColor = texture(MTLPixelFormatRGBA16Float, 2);
    memory->nearness = texture(MTLPixelFormatR16Float);
    memory->fineLight = texture(MTLPixelFormatRGBA16Float, 2);
    memory->fineDepth = texture(MTLPixelFormatR32Float, 2);
    memory->fineMotion = texture(MTLPixelFormatRG16Float, 2);
    memory->fineForget = texture(MTLPixelFormatR16Float, 2);
    memory->metalLightThenEnlarged = newTextureForScaler(memory->enlargedWidth(), memory->enlargedHeight());
    memory->guide = texture(MTLPixelFormatRGBA16Float);
    memory->roughGuide = texture(MTLPixelFormatRGBA16Float);
    memory->exposedThenSmoothed = splitLight();
    memory->smoothed = splitLight();
    for (ReusableTextures* reusable : {&memory->reusableOfLastPicture, &memory->reusableOfNextPicture}) {
        reusable->light = splitLight();
        reusable->guide = texture(MTLPixelFormatRGBA16Float);
        reusable->fineSurfaces = texture(MTLPixelFormatRG32Uint, 2);
        reusable->surfaces = texture(MTLPixelFormatRG32Uint);
        reusable->history = texture(MTLPixelFormatRGBA16Float);
    }
    const size_t nearCells = cellsToCover(maxPrintWidth, maxPrintHeight, kMinNearCellPixels);
    const size_t farCells = cellsToCover(maxPrintWidth, maxPrintHeight, kMinFarCellPixels);
    const size_t printPixels = static_cast<size_t>(maxPrintWidth) * maxPrintHeight;
    memory->nearBloom = chip.newBuffer(nearCells * sizeof(float4), MTLResourceStorageModePrivate);
    memory->farBloom = chip.newBuffer(farCells * sizeof(float4), MTLResourceStorageModePrivate);
    memory->print = chip.newBuffer(printPixels * 4);
    allAllocated = allAllocated && memory->metalLightThenEnlarged && memory->nearBloom && memory->farBloom;
    if (!allAllocated || !memory->print) return nullptr;
    return memory;
}

class PreviewPasses {
public:
    PreviewPasses(const Programs& programs, const World& world, const View& view, const Settings& settings,
                  double scale, uint picturesRendered, std::shared_ptr<PreviewMemory> memory,
                  id<MTLFXTemporalScaler> scaler, const RenderedPicture& last);

    std::vector<Chip::Work> tracing(double msPerPixel) const;
    std::vector<Chip::Piece> startPrinting() const;
    const Chip::ThingsOnChip& things() const { return things_; }
    int tracedWidth() const { return tracedWidth_; }
    int tracedHeight() const { return tracedHeight_; }
    int printWidth() const { return preview_.printSize.x; }
    int printHeight() const { return preview_.printSize.y; }
    id<MTLFXTemporalScaler> usedScaler() const { return scaler_; }

private:
    Chip::Work findingSurfaces() const;
    Chip::Work exposing(uint firstRow, uint rows) const;
    Chip::Work reusingLight() const;
    Chip::Work smoothing(int spacing, const SplitLight& from, const SplitLight& to) const;
    Chip::Work composing(const SplitLight& smoothedLight) const;
    Chip::Work retracingSmallMetal() const;
    Chip::Work following() const;
    Chip::Piece startEnlarging() const;
    Chip::Work developing() const;
    void bind(id<MTLComputeCommandEncoder> encoder, const Preview& preview) const;
    void bindScene(id<MTLComputeCommandEncoder> encoder) const;

    const Programs& programs_;
    const World& world_;
    const View& view_;
    const uint tracedWidth_, tracedHeight_;
    const std::shared_ptr<PreviewMemory> memory_;
    const Chip::ThingsOnChip things_;
    id<MTLFXTemporalScaler> scaler_;
    bool scalerKnowsLast_ = false;
    ReusableTextures now_, before_;
    View viewBefore_;
    id<MTLBuffer> placementsBefore_;
    Preview preview_;
};

void dispatch(id<MTLComputeCommandEncoder> encoder, id<MTLComputePipelineState> program, uint across, uint down) {
    [encoder setComputePipelineState:program];
    [encoder dispatchThreads:MTLSizeMake(across, down, 1) threadsPerThreadgroup:MTLSizeMake(8, 8, 1)];
}

bool looksTheSame(const Look& a, const Look& b) {
    return simd::all(a.color == b.color) && a.roughness == b.roughness && a.metallic == b.metallic && a.kind == b.kind;
}

bool haveSameThings(const World& a, const World& b) {
    if (a.thingCount() != b.thingCount()) return false;
    for (size_t thing = 0; thing < a.thingCount(); ++thing) {
        const bool isSameShape = a.shapes()[a.shapeOf(thing)] == b.shapes()[b.shapeOf(thing)];
        if (!isSameShape || !looksTheSame(a.placement(thing).look, b.placement(thing).look)) return false;
    }
    return true;
}

PreviewPasses::PreviewPasses(const Programs& programs, const World& world, const View& view, const Settings& settings,
                             double scale, uint picturesRendered, std::shared_ptr<PreviewMemory> memory,
                             id<MTLFXTemporalScaler> scaler, const RenderedPicture& last)
    : programs_(programs),
      world_(world),
      view_(view),
      tracedWidth_(std::clamp(static_cast<int>(view.width * scale / 2), 1, memory->maxTracedWidth)),
      tracedHeight_(std::clamp(static_cast<int>(view.height * scale / 2), 1, memory->maxTracedHeight)),
      memory_(std::move(memory)),
      things_(Chip::instance().arrange(world)) {
    const simd::uint2 kFinePixelsInTurn[] = {{0, 0}, {1, 1}, {1, 0}, {0, 1}};
    const simd::uint2 fineSize = simd::make_uint2(2 * tracedWidth_, 2 * tracedHeight_);
    const bool canEnlarge =
        MotionScaler::canEnlarge(fineSize.x, fineSize.y, memory_->enlargedWidth(), memory_->enlargedHeight());
    scaler_ = canEnlarge ? scaler : nil;
    ReusableTextures& reusable = memory_->reusableOfNextPicture;
    reusable.tracedFinePixel = kFinePixelsInTurn[picturesRendered % 4];
    reusable.size = simd::make_uint2(tracedWidth_, tracedHeight_);
    const bool reusesLast = last.memory && last.world && last.world->thingCount() == world.thingCount();
    scalerKnowsLast_ = reusesLast && last.scaler == scaler_ && haveSameThings(*last.world, world);
    const bool gathersFinerDetail = scaler_ && scalerKnowsLast_;
    reusable.jitter = gathersFinerDetail ? jitterInFinePixels(picturesRendered) : simd::make_float2(0, 0);
    now_ = reusable;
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
    preview_.jitter = now_.jitter;
    preview_.jitterBefore = before_.jitter;
    preview_.printSize = scaler_ ? simd::make_uint2(memory_->maxPrintWidth, memory_->maxPrintHeight) : fineSize;
    preview_.enlargedPixelsAcrossPrintPixel = scaler_ ? memory_->enlargedPixelsAcrossPrintPixel : 1;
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

std::vector<Chip::Work> PreviewPasses::tracing(double msPerPixel) const {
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
    works.push_back(composing(smoothedLight));
    works.push_back(retracingSmallMetal());
    if (scaler_) works.push_back(following());
    return works;
}

Chip::Work PreviewPasses::findingSurfaces() const {
    return [this](id<MTLComputeCommandEncoder> encoder) {
        bind(encoder, preview_);
        bindScene(encoder);
        [encoder setTexture:now_.surfaces atIndex:kSurfacesTexture];
        [encoder setTexture:now_.fineSurfaces atIndex:kFineSurfacesTexture];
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
        [encoder setTexture:memory_->nearness atIndex:kNearnessOutTexture];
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
        [encoder setTexture:memory_->roughGuide atIndex:kGuideOutTexture];
        dispatch(encoder, programs_.guide, tracedWidth_, tracedHeight_);
        const int wideSpacing = 2;
        [encoder setBytes:&wideSpacing length:sizeof wideSpacing atIndex:kSpacingBuffer];
        [encoder setTexture:memory_->roughGuide atIndex:kGuideTexture];
        [encoder setTexture:memory_->guide atIndex:kGuideOutTexture];
        dispatch(encoder, programs_.guide, tracedWidth_, tracedHeight_);

        [encoder setBuffer:things_.placements offset:0 atIndex:kPlacementsBuffer];
        [encoder setBytes:&viewBefore_ length:sizeof viewBefore_ atIndex:kViewBeforeBuffer];
        [encoder setBuffer:placementsBefore_ offset:0 atIndex:kPlacementsBeforeBuffer];
        [encoder setTexture:memory_->guide atIndex:kGuideTexture];
        [encoder setTexture:now_.guide atIndex:kGuideOutTexture];
        [encoder setTexture:now_.light.matteAndNoise atIndex:kMatteLightOutTexture];
        [encoder setTexture:now_.light.restAndNoise atIndex:kRestOutTexture];
        [encoder setTexture:now_.history atIndex:kHistoryOutTexture];
        [encoder setTexture:before_.light.matteAndNoise atIndex:kMatteLightBeforeTexture];
        [encoder setTexture:before_.light.restAndNoise atIndex:kRestBeforeTexture];
        [encoder setTexture:before_.surfaces atIndex:kSurfacesBeforeTexture];
        [encoder setTexture:before_.guide atIndex:kGuideBeforeTexture];
        [encoder setTexture:before_.history atIndex:kHistoryBeforeTexture];
        [encoder setTexture:memory_->nearness atIndex:kNearnessTexture];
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
        [encoder setTexture:now_.history atIndex:kHistoryTexture];
        [encoder setTexture:to.matteAndNoise atIndex:kMatteLightOutTexture];
        [encoder setTexture:to.restAndNoise atIndex:kRestOutTexture];
        dispatch(encoder, programs_.smooth, tracedWidth_, tracedHeight_);
    };
}

Chip::Work PreviewPasses::composing(const SplitLight& smoothedLight) const {
    return [=](id<MTLComputeCommandEncoder> encoder) {
        bind(encoder, preview_);
        [encoder setTexture:now_.surfaces atIndex:kSurfacesTexture];
        [encoder setTexture:smoothedLight.matteAndNoise atIndex:kMatteLightTexture];
        [encoder setTexture:smoothedLight.restAndNoise atIndex:kRestTexture];
        [encoder setTexture:memory_->matteColor atIndex:kMatteColorTexture];
        [encoder setTexture:now_.fineSurfaces atIndex:kFineSurfacesTexture];
        [encoder setTexture:memory_->fineLight atIndex:kFineLightTexture];
        dispatch(encoder, programs_.compose, 2 * tracedWidth_, 2 * tracedHeight_);
    };
}

Chip::Work PreviewPasses::retracingSmallMetal() const {
    return [this](id<MTLComputeCommandEncoder> encoder) {
        bind(encoder, preview_);
        bindScene(encoder);
        [encoder setTexture:now_.fineSurfaces atIndex:kFineSurfacesTexture];
        [encoder setTexture:memory_->metalLightThenEnlarged atIndex:kLightTexture];
        [encoder setTexture:memory_->fineLight atIndex:kFineLightTexture];
        dispatch(encoder, programs_.traceSmallMetal, 2 * tracedWidth_, 2 * tracedHeight_);
        dispatch(encoder, programs_.smoothSmallMetal, 2 * tracedWidth_, 2 * tracedHeight_);
    };
}

Chip::Work PreviewPasses::following() const {
    return [this](id<MTLComputeCommandEncoder> encoder) {
        bind(encoder, preview_);
        [encoder setBuffer:things_.placements offset:0 atIndex:kPlacementsBuffer];
        [encoder setBytes:&viewBefore_ length:sizeof viewBefore_ atIndex:kViewBeforeBuffer];
        [encoder setBuffer:placementsBefore_ offset:0 atIndex:kPlacementsBeforeBuffer];
        [encoder setTexture:now_.fineSurfaces atIndex:kFineSurfacesTexture];
        [encoder setTexture:before_.fineSurfaces atIndex:kSurfacesBeforeTexture];
        [encoder setTexture:memory_->fineDepth atIndex:kFineDepthTexture];
        [encoder setTexture:memory_->fineMotion atIndex:kFineMotionTexture];
        [encoder setTexture:memory_->fineForget atIndex:kFineForgetTexture];
        dispatch(encoder, programs_.follow, 2 * tracedWidth_, 2 * tracedHeight_);
    };
}

Chip::Piece PreviewPasses::startEnlarging() const {
    scaler_.colorTexture = memory_->fineLight;
    scaler_.depthTexture = memory_->fineDepth;
    scaler_.motionTexture = memory_->fineMotion;
    scaler_.reactiveMaskTexture = memory_->fineForget;
    scaler_.outputTexture = memory_->metalLightThenEnlarged;
    scaler_.inputContentWidth = 2 * tracedWidth_;
    scaler_.inputContentHeight = 2 * tracedHeight_;
    scaler_.jitterOffsetX = -preview_.jitter.x;
    scaler_.jitterOffsetY = -preview_.jitter.y;
    scaler_.reset = !scalerKnowsLast_;
    const id<MTLCommandBuffer> commands = [Chip::instance().queue() commandBuffer];
    [scaler_ encodeToCommandBuffer:commands];
    [commands commit];
    return {commands, false};
}

std::vector<Chip::Piece> PreviewPasses::startPrinting() const {
    std::vector<Chip::Piece> pieces;
    if (scaler_) pieces.push_back(startEnlarging());
    pieces.push_back(Chip::instance().start(developing(), Chip::PieceKind::Preview));
    return pieces;
}

Chip::Work PreviewPasses::developing() const {
    return [this](id<MTLComputeCommandEncoder> encoder) {
        const simd::uint2 size = preview_.printSize;
        const double sharePrinted = static_cast<double>(size.x) / view_.width;
        const double nearCell = nearBloomCellPixels(view_.width, view_.height) * sharePrinted;
        const int nearCellPixels = std::max(kMinNearCellPixels, static_cast<int>(std::lround(nearCell)));
        const BloomGrid nearGrid = bloomGridOver(size.x, size.y, nearCellPixels);
        const BloomGrid farGrid = bloomGridOver(size.x, size.y, nearCellPixels * kNearCellsPerFarCell);
        bind(encoder, preview_);
        [encoder setTexture:memory_->fineLight atIndex:kFineLightTexture];
        [encoder setTexture:scaler_ ? memory_->metalLightThenEnlarged : memory_->fineLight atIndex:kLightTexture];
        [encoder setBytes:&nearGrid length:sizeof nearGrid atIndex:kNearGridBuffer];
        [encoder setBuffer:memory_->nearBloom offset:0 atIndex:kNearBloomBuffer];
        [encoder setBytes:&farGrid length:sizeof farGrid atIndex:kFarGridBuffer];
        [encoder setBuffer:memory_->farBloom offset:0 atIndex:kFarBloomBuffer];
        [encoder setBuffer:memory_->print offset:0 atIndex:kPrintBuffer];
        dispatch(encoder, programs_.averageNearCells, nearGrid.cells.x, nearGrid.cells.y);
        dispatch(encoder, programs_.averageFarCells, farGrid.cells.x, farGrid.cells.y);
        dispatch(encoder, programs_.develop, size.x, size.y);
    };
}

enum class Outcome { Rendered, Stopped, ChipFailed };

bool finishAll(const std::vector<Chip::Piece>& pieces) {
    double ms = 0;
    bool allCompleted = true;
    for (const Chip::Piece& piece : pieces) {
        const bool completed = Chip::instance().finish(piece, ms);
        allCompleted = allCompleted && completed;
    }
    return allCompleted;
}

Outcome runAllAtOnce(const std::vector<Chip::Work>& tracing, const PreviewPasses& passes) {
    std::vector<Chip::Piece> pieces;
    for (const Chip::Work& work : tracing) {
        pieces.push_back(Chip::instance().start(work, Chip::PieceKind::Preview));
    }
    for (const Chip::Piece& piece : passes.startPrinting()) pieces.push_back(piece);
    return finishAll(pieces) ? Outcome::Rendered : Outcome::ChipFailed;
}

Outcome runTwoAtATime(const std::vector<Chip::Work>& tracing, const PreviewPasses& passes,
                      const std::atomic<bool>* stop) {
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
    for (const Chip::Work& work : tracing) {
        if (running.size() == 2) finishOldest();
        stopped = stop && *stop;
        if (stopped || !allCompleted) break;
        running.push_back(chip.start(work, Chip::PieceKind::Preview));
    }
    while (!running.empty()) finishOldest();
    if (!allCompleted) return Outcome::ChipFailed;
    if (stopped) return Outcome::Stopped;
    return finishAll(passes.startPrinting()) ? Outcome::Rendered : Outcome::ChipFailed;
}

}

struct MetalPreview::Implementation {
    Programs programs;
    PreviewSize size;
    RenderedPicture last;
    MotionScaler scaler;
    bool isTooSmallToEnlarge = false;
    uint picturesRendered = 0;
    double tracedSamples = 0;
    std::string failure;

    std::shared_ptr<PreviewMemory> memoryFor(const View& view) const;
    Outcome attempt(const std::shared_ptr<const World>& world, const View& view, const Settings& settings,
                    double scale, PreviewKind kind, const std::atomic<bool>* stop);
};

std::shared_ptr<PreviewMemory> MetalPreview::Implementation::memoryFor(const View& view) const {
    const PreviewMemory* const known = last.memory.get();
    const simd::int2 size = maxPrintSize(view);
    if (known && known->maxPrintWidth == size.x && known->maxPrintHeight == size.y) return last.memory;
    return allocate(size.x, size.y);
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
    const bool isMoving = kind == PreviewKind::WhileMoving;
    const bool isBeingResized = isMoving && memory != last.memory;
    if (isBeingResized) {
        scaler = {};
    } else {
        scaler.startMaking(memory->enlargedWidth(), memory->enlargedHeight());
    }
    // Once the pictures are too small, that lasts until things stand still. Else the look would change back and forth.
    if (!isMoving) isTooSmallToEnlarge = false;
    const id<MTLFXTemporalScaler> madeScaler =
        isTooSmallToEnlarge || world->thingCount() > kMaxFollowedThings
            ? nil
            : scaler.madeFor(memory->enlargedWidth(), memory->enlargedHeight());
    const PreviewPasses passes(programs, *world, view, settings, scale, picturesRendered, memory, madeScaler, last);
    isTooSmallToEnlarge = isTooSmallToEnlarge || passes.usedScaler() != madeScaler;
    const Chip::ThingsOnChip& things = passes.things();
    if (!things.structure) return Outcome::ChipFailed;
    ++picturesRendered;
    const std::vector<Chip::Work> tracing = passes.tracing(size.msPerPixel());
    const Outcome outcome = isMoving ? runAllAtOnce(tracing, passes) : runTwoAtATime(tracing, passes, stop);
    [things.buildCommands waitUntilCompleted];
    if (things.buildCommands.status != MTLCommandBufferStatusCompleted) return Outcome::ChipFailed;
    if (outcome != Outcome::Rendered) return outcome;

    if (isMoving) size.learnCost(startedMs, 4.0 * passes.tracedWidth() * passes.tracedHeight());
    size.finished();
    std::swap(memory->reusableOfLastPicture, memory->reusableOfNextPicture);
    tracedSamples = static_cast<double>(kSamples) * passes.tracedWidth() * passes.tracedHeight();
    last.width = passes.printWidth();
    last.height = passes.printHeight();
    last.memory = memory;
    last.scaler = passes.usedScaler();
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
        programs.compose = chip.program(@"previewCompose");
        programs.traceSmallMetal = chip.program(@"previewTraceSmallMetal");
        programs.smoothSmallMetal = chip.program(@"previewSmoothSmallMetal");
        programs.follow = chip.program(@"previewFollow");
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
        const simd::int2 printSize = maxPrintSize(view);
        const double smallestScale = isEnlargedToTwice(printSize.x, printSize.y) ? kSmallestScaleEnlargedToTwice : 0;
        const double affordableScale = kind == PreviewKind::WhileMoving
                                           ? size.scaleForMoving(viewPixels, budgetMs)
                                           : size.scaleForStandingStill(viewPixels, budgetMs);
        const double scale = std::max(affordableScale, smallestScale);
        for (int attempt = 0; attempt < kMaxAttempts; ++attempt) {
            const Outcome outcome = implementation_->attempt(world, view, settings, scale, kind, stop);
            if (outcome != Outcome::ChipFailed) return outcome == Outcome::Rendered;
            implementation_->last.scaler = nil;
        }
        if (implementation_->failure.empty()) implementation_->failure = kGaveUpOnAllAttempts;
    }
    return false;
}

void MetalPreview::releaseMemory() {
    @autoreleasepool {
        implementation_->last = {};
        implementation_->scaler = {};
    }
}

const std::string& MetalPreview::failure() const { return implementation_->failure; }
int MetalPreview::width() const { return implementation_->last.width; }
int MetalPreview::height() const { return implementation_->last.height; }
double MetalPreview::tracedSamples() const { return implementation_->tracedSamples; }
const unsigned char* MetalPreview::bgra() const {
    return static_cast<const unsigned char*>(implementation_->last.memory->print.contents);
}

}
