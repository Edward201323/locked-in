#include "metal_preview.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstring>
#include <iterator>
#include <map>
#include <optional>

#include "automatic_exposure.h"
#include "film_curve.h"
#include "enlarging_at_work.h"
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
const double kChipFallsAsleepAfterMs = 100;
const int kMostBlurTilesAcross = 32;
const int kFewestBlurTilePixels = 8;
const double kScales[] = {1,    0.9,  0.8,  0.71, 0.63, 0.56, 0.5,  0.44, 0.39,
                          0.35, 0.31, 0.27, 0.24, 0.21, 0.18, 0.15, 0.12, 0.1};
const int kSmallestScaleIndex = static_cast<int>(std::size(kScales)) - 1;

struct Programs {
    id<MTLComputePipelineState> surfaces, expose, traceMoreLampRays, traceSmallMetal, follow;
    id<MTLComputePipelineState> gatherLamps, spreadReach, reach;
    id<MTLComputePipelineState> guide, reuseLight, smooth, compose;
    id<MTLComputePipelineState> reuseFineLamps, smoothFineLamps, addFineLamps, smoothSmallMetal, traceThinEdges;
    id<MTLComputePipelineState> averageNearCells, averageFarCells, develop, developOfSensor;
    id<MTLComputePipelineState> prepareBlur, widestBlurInTile, blur;

    std::string whyNoBlur;

    void loadBlur(bool forBentView);
};

struct ReusableTextures {
    SplitLight light;
    id<MTLTexture> fineSurfaces, surfaces, guide, historyFrames, shine, fineLampShare;
    id<MTLTexture> fineLampOrSmallMetalLight;
    simd::uint2 size{0, 0}, tracedFinePixel{0, 0};
    simd::float2 jitter{0, 0};
};

struct BlurMemory {
    id<MTLTexture> light, smear, tiles;
};

struct PreviewMemory {
    int maxPrintWidth = 0, maxPrintHeight = 0;
    int enlargedPixelsAcrossPrintPixel = 1;
    int maxTracedWidth = 0, maxTracedHeight = 0;
    id<MTLTexture> matteColor;
    SplitLight exposedThenSmoothed, smoothed;
    id<MTLTexture> guide, roughGuide;
    id<MTLTexture> fineLampA, fineLampB, finePenumbra, unshadowedFineLamp;
    id<MTLTexture> shineA, shineB, penumbraA, penumbraB, reachA, reachB;
    id<MTLTexture> fineLight, fineDepth, fineMotion, fineForget, metalLightThenEnlarged;
    ReusableTextures reusableOfLastPicture, reusableOfNextPicture;
    id<MTLBuffer> nearBloom, farBloom, print;
    BlurMemory blur;

    int enlargedWidth() const { return enlargedPixelsAcrossPrintPixel * maxPrintWidth; }
    int enlargedHeight() const { return enlargedPixelsAcrossPrintPixel * maxPrintHeight; }
};

struct RenderedPicture {
    int width = 0, height = 0;
    std::shared_ptr<PreviewMemory> memory;
    id<MTLFXTemporalScaler> scaler;
    std::shared_ptr<const World> world;
    uint withTheseThings = 0;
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

private:
    int firstScaleIndexWithin(int firstIndex, double viewPixels, double budgetMs) const;
    double expectedMs(int scaleIndex, double viewPixels) const {
        return kScales[scaleIndex] * kScales[scaleIndex] * viewPixels * msPerPixel_;
    }

    double msPerPixel_ = kFirstGuessOfMsPerPixel;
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
    memory->fineLight = texture(MTLPixelFormatRGBA16Float, 2);
    memory->fineDepth = texture(MTLPixelFormatR32Float, 2);
    memory->fineMotion = texture(MTLPixelFormatRG16Float, 2);
    memory->fineForget = texture(MTLPixelFormatR16Float, 2);
    memory->metalLightThenEnlarged = newTextureForScaler(memory->enlargedWidth(), memory->enlargedHeight());
    for (id<MTLTexture> __strong* fine :
         {&memory->fineLampA, &memory->fineLampB, &memory->finePenumbra, &memory->unshadowedFineLamp}) {
        *fine = texture(MTLPixelFormatRGBA16Float, 2);
    }
    for (id<MTLTexture> __strong* half : {&memory->shineA, &memory->shineB, &memory->penumbraA, &memory->penumbraB,
                                          &memory->reachA, &memory->reachB}) {
        *half = texture(MTLPixelFormatRGBA16Float);
    }
    memory->guide = texture(MTLPixelFormatRGBA16Float);
    memory->roughGuide = texture(MTLPixelFormatRGBA16Float);
    memory->exposedThenSmoothed = splitLight();
    memory->smoothed = splitLight();
    for (ReusableTextures* reusable : {&memory->reusableOfLastPicture, &memory->reusableOfNextPicture}) {
        reusable->light = splitLight();
        reusable->guide = texture(MTLPixelFormatRGBA16Float);
        reusable->shine = texture(MTLPixelFormatRGBA16Float);
        reusable->fineLampOrSmallMetalLight = texture(MTLPixelFormatRGBA16Float, 2);
        reusable->fineLampShare = texture(MTLPixelFormatRGBA16Float, 2);
        reusable->fineSurfaces = texture(MTLPixelFormatRG32Uint, 2);
        reusable->surfaces = texture(MTLPixelFormatRG32Uint);
        reusable->historyFrames = texture(MTLPixelFormatRG16Float);
    }
    const size_t nearCells = cellsToCover(maxPrintWidth, maxPrintHeight, kMinNearCellPixels);
    const size_t farCells = cellsToCover(maxPrintWidth, maxPrintHeight, kMinFarCellPixels);
    const size_t printPixels = static_cast<size_t>(maxPrintWidth) * maxPrintHeight;
    memory->nearBloom = chip.newBuffer(nearCells * sizeof(float4), MTLResourceStorageModePrivate);
    memory->farBloom = chip.newBuffer(farCells * sizeof(float4));
    memory->print = chip.newBuffer(printPixels * 4);
    allAllocated = allAllocated && memory->metalLightThenEnlarged && memory->nearBloom && memory->farBloom;
    if (!allAllocated || !memory->print) return nullptr;
    return memory;
}

bool addBlurMemory(PreviewMemory& memory) {
    if (memory.blur.smear && memory.blur.tiles && memory.blur.light) return true;
    Chip& chip = Chip::instance();
    const int width = memory.maxPrintWidth, height = memory.maxPrintHeight;
    memory.blur.smear = chip.newPrivateTexture(MTLPixelFormatRG16Float, width, height);
    memory.blur.tiles = chip.newPrivateTexture(MTLPixelFormatRGBA16Float, kMostBlurTilesAcross, cellsToCover(height, kFewestBlurTilePixels));
    memory.blur.light = chip.newPrivateTexture(MTLPixelFormatRGBA16Float, width, height);
    return memory.blur.smear && memory.blur.tiles && memory.blur.light;
}

struct LightAndShine {
    SplitLight light;
    id<MTLTexture> shine;
};

class PreviewPasses {
public:
    PreviewPasses(const Programs& programs, const World& world, const View& view, const Settings& settings,
                  double scale, PreviewKind kind, uint picturesRendered, std::shared_ptr<PreviewMemory> memory,
                  id<MTLFXTemporalScaler> scaler, const RenderedPicture& last);

    Chip::Work tracing() const;
    std::vector<Chip::Piece> startPrinting() const;
    Chip::Work printing(const Sensor& sensor) const;
    CoarseLight coarseLight() const;
    const Chip::ThingsOnChip& things() const { return things_; }
    int tracedWidth() const { return tracedWidth_; }
    int tracedHeight() const { return tracedHeight_; }
    int printWidth() const { return preview_.printSize.x; }
    int printHeight() const { return preview_.printSize.y; }
    id<MTLFXTemporalScaler> usedScaler() const { return scaler_; }
    uint picturesWithTheseThings() const { return preview_.picturesWithTheseThings; }

private:
    Chip::Work findingSurfaces() const;
    Chip::Work exposing() const;
    Chip::Work tracingSmallMetal() const;
    Chip::Work gatheringLamps() const;
    Chip::Work spreadingReach(int spacing, id<MTLTexture> penumbra, id<MTLTexture> reach, id<MTLTexture> nextPenumbra,
                              id<MTLTexture> nextReach) const;
    Chip::Work invertingReach() const;
    Chip::Work guiding(int spacing) const;
    Chip::Work reusingLight() const;
    Chip::Work smoothing(int spacing, const LightAndShine& from, const LightAndShine& to) const;
    Chip::Work composing(const LightAndShine& smoothed) const;
    Chip::Work tracingMoreLampRays() const;
    Chip::Work reusingFineLamps() const;
    Chip::Work smoothingFineLamps(int spacing, id<MTLTexture> from, id<MTLTexture> to) const;
    Chip::Work addingFineLamps(id<MTLTexture> smoothedLamp) const;
    Chip::Work smoothingSmallMetal() const;
    Chip::Work tracingThinEdges() const;
    Chip::Work following() const;
    Chip::Piece startEnlarging() const;
    Chip::Work blurring() const;
    BloomGrid bloomGrid(int cellsPerCell) const;
    void bind(id<MTLComputeCommandEncoder> encoder) const;
    void bindPictureBefore(id<MTLComputeCommandEncoder> encoder) const;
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
    std::array<int, kMaxFollowedThings> thingsBefore_{};
    Preview preview_;
    std::optional<Blur> blur_;
};

void dispatch(id<MTLComputeCommandEncoder> encoder, id<MTLComputePipelineState> program, uint across, uint down) {
    [encoder setComputePipelineState:program];
    [encoder dispatchThreads:MTLSizeMake(across, down, 1) threadsPerThreadgroup:MTLSizeMake(8, 8, 1)];
}

bool looksTheSame(const Look& a, const Look& b) {
    return simd::all(a.color == b.color) && a.roughness == b.roughness && a.metallic == b.metallic &&
           a.kind == b.kind && simd::all(a.patternAlong == b.patternAlong) &&
           a.gridOn == b.gridOn && simd::all(a.halfOfGridMetres == b.halfOfGridMetres) &&
           simd::all(a.gridCrossing == b.gridCrossing);
}

std::map<int, std::vector<int>> thingsOfParts(const World& world) {
    std::map<int, std::vector<int>> things;
    for (size_t thing = 0; thing < world.thingCount(); ++thing) {
        things[world.partOf(thing)].push_back(static_cast<int>(thing));
    }
    return things;
}

std::vector<int> thingNumbersInWorldBefore(const World& world, const World& worldBefore) {
    std::vector<int> thingsBefore(world.thingCount(), kNotThereBefore);
    const std::map<int, std::vector<int>> partsBefore = thingsOfParts(worldBefore);
    for (const auto& [part, things] : thingsOfParts(world)) {
        const auto before = partsBefore.find(part);
        if (before == partsBefore.end() || before->second.size() != things.size()) continue;
        // If a part's things came in another order than before, they would get each other's light.
        for (size_t i = 0; i < things.size(); ++i) thingsBefore[things[i]] = before->second[i];
    }
    return thingsBefore;
}

bool isAnotherScene(const World& worldBefore, const std::vector<int>& thingsBefore) {
    const auto news = std::count(thingsBefore.begin(), thingsBefore.end(), kNotThereBefore);
    const bool someWent = thingsBefore.size() - news < worldBefore.thingCount();
    return news > 0 && someWent;
}

bool anyOfSameThingsMoved(const World& world, const World& worldBefore, const std::vector<int>& thingsBefore) {
    for (size_t thing = 0; thing < world.thingCount(); ++thing) {
        const Placement &now = world.placement(thing), &before = worldBefore.placement(thingsBefore[thing]);
        if (std::memcmp(now.toWorld, before.toWorld, sizeof now.toWorld) != 0) return true;
    }
    return false;
}

bool sameThingsLookTheSame(const World& world, const World& worldBefore, const std::vector<int>& thingsBefore) {
    for (size_t thing = 0; thing < world.thingCount(); ++thing) {
        const int before = thingsBefore[thing];
        const bool isSameShape =
            world.shapes()[world.shapeOf(thing)] == worldBefore.shapes()[worldBefore.shapeOf(before)];
        const bool isSameLook = looksTheSame(world.placement(thing).look, worldBefore.placement(before).look);
        if (!isSameShape || !isSameLook) return false;
    }
    return true;
}

bool blurs(const View& view) { return view.lensRadiusMetres > 0 || view.shutterSeconds > 0; }

float smearPerMotion(const View& view, const View& before) {
    const double kFastestCameraMetresPerSecond = 5;
    const double seconds = 1e-6 * (view.worldMicroseconds - before.worldMicroseconds);
    const bool hasJumped = simd::distance(view.eye, before.eye) > kFastestCameraMetresPerSecond * seconds;
    return seconds > 0 && !hasJumped ? static_cast<float>(view.shutterSeconds / seconds) : 0;
}

Blur blurOf(simd::uint2 printSize, float smearPerMotion) {
    const int tilePixels = std::max(kFewestBlurTilePixels, cellsToCover(printSize.x, kMostBlurTilesAcross));
    const uint across = cellsToCover(printSize.x, tilePixels), down = cellsToCover(printSize.y, tilePixels);
    return {simd::make_uint2(across, down), static_cast<uint>(tilePixels), smearPerMotion};
}

PreviewPasses::PreviewPasses(const Programs& programs, const World& world, const View& view, const Settings& settings,
                             double scale, PreviewKind kind, uint picturesRendered,
                             std::shared_ptr<PreviewMemory> memory, id<MTLFXTemporalScaler> scaler, const RenderedPicture& last)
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
    const std::vector<int> before = last.world ? thingNumbersInWorldBefore(world, *last.world) : std::vector<int>{};
    const bool reusesLast = last.memory && last.world && !isAnotherScene(*last.world, before) &&
                            last.world->room.lightRigIndex == world.room.lightRigIndex;
    std::copy_n(before.begin(), std::min<size_t>(before.size(), kMaxFollowedThings), thingsBefore_.begin());
    const bool hasSameThings = reusesLast && world.thingCount() == last.world->thingCount();
    scalerKnowsLast_ = hasSameThings && last.scaler == scaler_ && sameThingsLookTheSame(world, *last.world, before);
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
    preview_.firstSample = picturesRendered * kSamples;
    preview_.samples = kSamples;
    preview_.seed = settings.seed;
    preview_.mostBounces = settings.mostBounces;
    preview_.hasPictureBefore = reusesLast;
    preview_.picturesWithTheseThings = hasSameThings ? last.withTheseThings + 1 : 0;
    preview_.thingsMoved = !hasSameThings || anyOfSameThingsMoved(world, *last.world, before);
    preview_.maxHistoryFrames = kMaxHistoryFrames;
    preview_.jitter = now_.jitter;
    preview_.jitterBefore = before_.jitter;
    preview_.printSize = scaler_ ? simd::make_uint2(memory_->maxPrintWidth, memory_->maxPrintHeight) : fineSize;
    preview_.enlargedPixelsAcrossPrintPixel = scaler_ ? memory_->enlargedPixelsAcrossPrintPixel : 1;
    const bool isSmeared = kind == PreviewKind::WhileMoving && reusesLast;
    if (blurs(view)) blur_ = blurOf(preview_.printSize, isSmeared ? smearPerMotion(view, last.view) : 0);
}

void PreviewPasses::bind(id<MTLComputeCommandEncoder> encoder) const {
    [encoder setBytes:&preview_ length:sizeof preview_ atIndex:kPreviewBuffer];
    [encoder setBytes:&view_ length:sizeof view_ atIndex:kViewBuffer];
}

void PreviewPasses::bindPictureBefore(id<MTLComputeCommandEncoder> encoder) const {
    [encoder setBuffer:things_.placements offset:0 atIndex:kPlacementsBuffer];
    [encoder setBytes:&viewBefore_ length:sizeof viewBefore_ atIndex:kViewBeforeBuffer];
    [encoder setBuffer:placementsBefore_ offset:0 atIndex:kPlacementsBeforeBuffer];
    [encoder setBytes:thingsBefore_.data() length:sizeof thingsBefore_ atIndex:kThingsBeforeBuffer];
}

void PreviewPasses::bindScene(id<MTLComputeCommandEncoder> encoder) const {
    Chip::instance().bindRoom(encoder, world_.room);
    [encoder setBuffer:Chip::instance().coatReflectance() offset:0 atIndex:kCoatReflectanceBuffer];
    [encoder setAccelerationStructure:things_.structure atBufferIndex:kThingsBuffer];
    [encoder setBuffer:things_.placements offset:0 atIndex:kPlacementsBuffer];
    [encoder setBuffer:things_.meshes offset:0 atIndex:kMeshesBuffer];
}

Chip::Work PreviewPasses::tracing() const {
    std::vector<std::vector<Chip::Work>> groupsOfIndependentPasses;
    groupsOfIndependentPasses.push_back({findingSurfaces()});
    groupsOfIndependentPasses.push_back({exposing(), tracingSmallMetal()});
    if (scaler_ || blur_) groupsOfIndependentPasses.back().push_back(following());
    groupsOfIndependentPasses.push_back({gatheringLamps(), guiding(1)});
    id<MTLTexture> penumbra = memory_->penumbraB, nextPenumbra = memory_->penumbraA;
    id<MTLTexture> reach = memory_->reachB, nextReach = memory_->reachA;
    for (const int spacing : {1, 2, 4, 8, 16}) {
        groupsOfIndependentPasses.push_back({spreadingReach(spacing, penumbra, reach, nextPenumbra, nextReach)});
        if (spacing == 1) groupsOfIndependentPasses.back().push_back(guiding(2));
        std::swap(penumbra, nextPenumbra);
        std::swap(reach, nextReach);
    }
    groupsOfIndependentPasses.push_back({reusingLight(), invertingReach()});

    std::vector<Chip::Work> atHalfSize;
    LightAndShine from = {now_.light, now_.shine};
    LightAndShine to = {memory_->exposedThenSmoothed, memory_->shineA};
    LightAndShine nextTarget = {memory_->smoothed, memory_->shineB};
    for (const int spacing : {1, 2, 4, 8, 16}) {
        atHalfSize.push_back(smoothing(spacing, from, to));
        from = to;
        std::swap(to, nextTarget);
    }
    atHalfSize.push_back(composing(from));

    std::vector<Chip::Work> atFullSize = {tracingMoreLampRays(), reusingFineLamps()};
    id<MTLTexture> fineFrom = now_.fineLampOrSmallMetalLight, fineTo = memory_->fineLampA,
                   nextFineTarget = memory_->fineLampB;
    for (const int spacing : {1, 2, 4, 8}) {
        atFullSize.push_back(smoothingFineLamps(spacing, fineFrom, fineTo));
        fineFrom = fineTo;
        std::swap(fineTo, nextFineTarget);
    }
    for (size_t i = 0; i < std::max(atHalfSize.size(), atFullSize.size()); ++i) {
        groupsOfIndependentPasses.push_back({});
        if (i < atFullSize.size()) groupsOfIndependentPasses.back().push_back(atFullSize[i]);
        if (i < atHalfSize.size()) groupsOfIndependentPasses.back().push_back(atHalfSize[i]);
    }
    groupsOfIndependentPasses.push_back({addingFineLamps(fineFrom)});
    groupsOfIndependentPasses.push_back({smoothingSmallMetal(), tracingThinEdges()});
    return [groupsOfIndependentPasses](id<MTLComputeCommandEncoder> encoder) {
        for (const std::vector<Chip::Work>& independentPasses : groupsOfIndependentPasses) {
            for (const Chip::Work& work : independentPasses) work(encoder);
            [encoder memoryBarrierWithScope:MTLBarrierScopeTextures];
        }
    };
}

Chip::Work PreviewPasses::exposing() const {
    return [this](id<MTLComputeCommandEncoder> encoder) {
        bind(encoder);
        bindScene(encoder);
        [encoder setTexture:memory_->exposedThenSmoothed.matteAndNoise atIndex:kMatteLightOutTexture];
        [encoder setTexture:memory_->exposedThenSmoothed.restAndNoise atIndex:kRestOutTexture];
        [encoder setTexture:memory_->shineA atIndex:kShineOutTexture];
        [encoder setTexture:memory_->reachA atIndex:kReachOutTexture];
        [encoder setTexture:memory_->reachB atIndex:kReachBeforeTexture];
        dispatch(encoder, programs_.expose, tracedWidth_, tracedHeight_);
    };
}

Chip::Work PreviewPasses::findingSurfaces() const {
    return [this](id<MTLComputeCommandEncoder> encoder) {
        bind(encoder);
        bindScene(encoder);
        [encoder setTexture:memory_->reachB atIndex:kReachBeforeTexture];
        [encoder setTexture:now_.surfaces atIndex:kSurfacesTexture];
        [encoder setTexture:now_.fineSurfaces atIndex:kFineSurfacesTexture];
        [encoder setTexture:memory_->matteColor atIndex:kMatteColorTexture];
        [encoder setTexture:memory_->fineLampA atIndex:kLampOutTexture];
        [encoder setTexture:memory_->unshadowedFineLamp atIndex:kUnshadowedLampTexture];
        [encoder setTexture:memory_->finePenumbra atIndex:kPenumbraOutTexture];
        dispatch(encoder, programs_.surfaces, 2 * tracedWidth_, 2 * tracedHeight_);
    };
}

Chip::Work PreviewPasses::tracingMoreLampRays() const {
    return [this](id<MTLComputeCommandEncoder> encoder) {
        bind(encoder);
        bindScene(encoder);
        [encoder setTexture:memory_->reachB atIndex:kReachTexture];
        [encoder setTexture:now_.fineSurfaces atIndex:kFineSurfacesTexture];
        [encoder setTexture:memory_->fineLampA atIndex:kLampOutTexture];
        dispatch(encoder, programs_.traceMoreLampRays, 2 * tracedWidth_, 2 * tracedHeight_);
    };
}

Chip::Work PreviewPasses::reusingFineLamps() const {
    return [this](id<MTLComputeCommandEncoder> encoder) {
        bind(encoder);
        [encoder setTexture:now_.fineSurfaces atIndex:kFineSurfacesTexture];
        bindPictureBefore(encoder);
        [encoder setTexture:memory_->fineLampA atIndex:kLampTexture];
        [encoder setTexture:memory_->reachA atIndex:kLampShareTexture];
        [encoder setTexture:memory_->reachB atIndex:kReachTexture];
        [encoder setTexture:now_.fineLampOrSmallMetalLight atIndex:kLampOutTexture];
        [encoder setTexture:now_.fineLampShare atIndex:kLampShareOutTexture];
        [encoder setTexture:before_.fineLampOrSmallMetalLight atIndex:kLampBeforeTexture];
        [encoder setTexture:before_.fineLampShare atIndex:kLampShareBeforeTexture];
        [encoder setTexture:before_.fineSurfaces atIndex:kSurfacesBeforeTexture];
        dispatch(encoder, programs_.reuseFineLamps, 2 * tracedWidth_, 2 * tracedHeight_);
    };
}

Chip::Work PreviewPasses::smoothingFineLamps(int spacing, id<MTLTexture> from, id<MTLTexture> to) const {
    return [=](id<MTLComputeCommandEncoder> encoder) {
        bind(encoder);
        [encoder setBytes:&spacing length:sizeof spacing atIndex:kSpacingBuffer];
        [encoder setTexture:now_.fineSurfaces atIndex:kFineSurfacesTexture];
        [encoder setTexture:from atIndex:kLampTexture];
        [encoder setTexture:now_.fineLampShare atIndex:kLampShareTexture];
        [encoder setTexture:memory_->reachB atIndex:kReachTexture];
        [encoder setTexture:to atIndex:kLampOutTexture];
        dispatch(encoder, programs_.smoothFineLamps, 2 * tracedWidth_, 2 * tracedHeight_);
    };
}

Chip::Work PreviewPasses::addingFineLamps(id<MTLTexture> smoothedLamp) const {
    return [=](id<MTLComputeCommandEncoder> encoder) {
        bind(encoder);
        [encoder setTexture:now_.fineSurfaces atIndex:kFineSurfacesTexture];
        Chip::instance().bindRoom(encoder, world_.room);
        [encoder setTexture:memory_->matteColor atIndex:kMatteColorTexture];
        [encoder setTexture:smoothedLamp atIndex:kLampTexture];
        [encoder setTexture:memory_->unshadowedFineLamp atIndex:kUnshadowedLampTexture];
        [encoder setTexture:memory_->fineLight atIndex:kFineLightTexture];
        dispatch(encoder, programs_.addFineLamps, 2 * tracedWidth_, 2 * tracedHeight_);
    };
}

Chip::Work PreviewPasses::smoothing(int spacing, const LightAndShine& from, const LightAndShine& to) const {
    return [=](id<MTLComputeCommandEncoder> encoder) {
        bind(encoder);
        [encoder setBytes:&spacing length:sizeof spacing atIndex:kSpacingBuffer];
        [encoder setTexture:now_.surfaces atIndex:kSurfacesTexture];
        [encoder setTexture:from.light.matteAndNoise atIndex:kMatteLightTexture];
        [encoder setTexture:from.light.restAndNoise atIndex:kRestTexture];
        [encoder setTexture:from.shine atIndex:kShineTexture];
        [encoder setTexture:memory_->reachB atIndex:kReachTexture];
        [encoder setTexture:to.light.matteAndNoise atIndex:kMatteLightOutTexture];
        [encoder setTexture:to.light.restAndNoise atIndex:kRestOutTexture];
        [encoder setTexture:to.shine atIndex:kShineOutTexture];
        dispatch(encoder, programs_.smooth, tracedWidth_, tracedHeight_);
    };
}

Chip::Work PreviewPasses::composing(const LightAndShine& smoothed) const {
    return [=](id<MTLComputeCommandEncoder> encoder) {
        bind(encoder);
        [encoder setTexture:now_.surfaces atIndex:kSurfacesTexture];
        Chip::instance().bindRoom(encoder, world_.room);
        [encoder setTexture:smoothed.shine atIndex:kShineTexture];
        [encoder setTexture:smoothed.light.matteAndNoise atIndex:kMatteLightTexture];
        [encoder setTexture:smoothed.light.restAndNoise atIndex:kRestTexture];
        [encoder setTexture:memory_->matteColor atIndex:kMatteColorTexture];
        [encoder setTexture:now_.fineSurfaces atIndex:kFineSurfacesTexture];
        [encoder setTexture:memory_->fineLight atIndex:kFineLightTexture];
        dispatch(encoder, programs_.compose, 2 * tracedWidth_, 2 * tracedHeight_);
    };
}

Chip::Work PreviewPasses::tracingSmallMetal() const {
    return [this](id<MTLComputeCommandEncoder> encoder) {
        bind(encoder);
        bindScene(encoder);
        [encoder setTexture:now_.fineSurfaces atIndex:kFineSurfacesTexture];
        [encoder setTexture:memory_->metalLightThenEnlarged atIndex:kLightTexture];
        [encoder setTexture:memory_->fineLight atIndex:kFineLightTexture];
        dispatch(encoder, programs_.traceSmallMetal, 2 * tracedWidth_, 2 * tracedHeight_);
    };
}

Chip::Work PreviewPasses::smoothingSmallMetal() const {
    return [this](id<MTLComputeCommandEncoder> encoder) {
        bind(encoder);
        bindScene(encoder);
        [encoder setTexture:now_.fineSurfaces atIndex:kFineSurfacesTexture];
        [encoder setTexture:memory_->metalLightThenEnlarged atIndex:kLightTexture];
        [encoder setTexture:memory_->fineLight atIndex:kFineLightTexture];
        bindPictureBefore(encoder);
        [encoder setTexture:before_.fineSurfaces atIndex:kSurfacesBeforeTexture];
        [encoder setTexture:before_.fineLampOrSmallMetalLight atIndex:kLampBeforeTexture];
        [encoder setTexture:now_.fineLampOrSmallMetalLight atIndex:kLampOutTexture];
        dispatch(encoder, programs_.smoothSmallMetal, 2 * tracedWidth_, 2 * tracedHeight_);
    };
}

Chip::Work PreviewPasses::tracingThinEdges() const {
    return [this](id<MTLComputeCommandEncoder> encoder) {
        bind(encoder);
        bindScene(encoder);
        [encoder setTexture:now_.fineSurfaces atIndex:kFineSurfacesTexture];
        [encoder setTexture:memory_->fineLight atIndex:kFineLightTexture];
        dispatch(encoder, programs_.traceThinEdges, 2 * tracedWidth_, 2 * tracedHeight_);
    };
}

Chip::Work PreviewPasses::gatheringLamps() const {
    return [this](id<MTLComputeCommandEncoder> encoder) {
        bind(encoder);
        [encoder setTexture:now_.surfaces atIndex:kSurfacesTexture];
        [encoder setTexture:now_.fineSurfaces atIndex:kFineSurfacesTexture];
        [encoder setTexture:memory_->fineLampA atIndex:kLampTexture];
        [encoder setTexture:memory_->finePenumbra atIndex:kPenumbraTexture];
        [encoder setTexture:memory_->reachA atIndex:kReachTexture];
        [encoder setTexture:memory_->penumbraB atIndex:kPenumbraOutTexture];
        [encoder setTexture:memory_->reachB atIndex:kReachOutTexture];
        dispatch(encoder, programs_.gatherLamps, tracedWidth_, tracedHeight_);
    };
}

Chip::Work PreviewPasses::spreadingReach(int spacing, id<MTLTexture> penumbra, id<MTLTexture> reach,
                                         id<MTLTexture> nextPenumbra, id<MTLTexture> nextReach) const {
    return [=](id<MTLComputeCommandEncoder> encoder) {
        bind(encoder);
        [encoder setTexture:now_.surfaces atIndex:kSurfacesTexture];
        [encoder setBytes:&spacing length:sizeof spacing atIndex:kSpacingBuffer];
        [encoder setTexture:penumbra atIndex:kPenumbraTexture];
        [encoder setTexture:reach atIndex:kReachTexture];
        [encoder setTexture:nextPenumbra atIndex:kPenumbraOutTexture];
        [encoder setTexture:nextReach atIndex:kReachOutTexture];
        dispatch(encoder, programs_.spreadReach, tracedWidth_, tracedHeight_);
    };
}

Chip::Work PreviewPasses::guiding(int spacing) const {
    return [=](id<MTLComputeCommandEncoder> encoder) {
        bind(encoder);
        [encoder setTexture:now_.surfaces atIndex:kSurfacesTexture];
        [encoder setTexture:memory_->exposedThenSmoothed.matteAndNoise atIndex:kMatteLightTexture];
        [encoder setTexture:memory_->exposedThenSmoothed.restAndNoise atIndex:kRestTexture];
        id<MTLTexture> guides[2] = {memory_->roughGuide, memory_->guide};
        [encoder setBytes:&spacing length:sizeof spacing atIndex:kSpacingBuffer];
        [encoder setTexture:guides[spacing % 2] atIndex:kGuideTexture];
        [encoder setTexture:guides[spacing - 1] atIndex:kGuideOutTexture];
        dispatch(encoder, programs_.guide, tracedWidth_, tracedHeight_);
    };
}

Chip::Work PreviewPasses::reusingLight() const {
    return [this](id<MTLComputeCommandEncoder> encoder) {
        bind(encoder);
        [encoder setTexture:now_.surfaces atIndex:kSurfacesTexture];
        [encoder setTexture:memory_->exposedThenSmoothed.matteAndNoise atIndex:kMatteLightTexture];
        [encoder setTexture:memory_->exposedThenSmoothed.restAndNoise atIndex:kRestTexture];
        bindPictureBefore(encoder);
        [encoder setTexture:memory_->guide atIndex:kGuideTexture];
        [encoder setTexture:memory_->shineA atIndex:kShineTexture];
        [encoder setTexture:memory_->reachA atIndex:kReachTexture];
        [encoder setTexture:now_.guide atIndex:kGuideOutTexture];
        [encoder setTexture:now_.light.matteAndNoise atIndex:kMatteLightOutTexture];
        [encoder setTexture:now_.light.restAndNoise atIndex:kRestOutTexture];
        [encoder setTexture:now_.shine atIndex:kShineOutTexture];
        [encoder setTexture:now_.historyFrames atIndex:kHistoryFramesOutTexture];
        [encoder setTexture:before_.light.matteAndNoise atIndex:kMatteLightBeforeTexture];
        [encoder setTexture:before_.light.restAndNoise atIndex:kRestBeforeTexture];
        [encoder setTexture:before_.shine atIndex:kShineBeforeTexture];
        [encoder setTexture:before_.surfaces atIndex:kSurfacesBeforeTexture];
        [encoder setTexture:before_.guide atIndex:kGuideBeforeTexture];
        [encoder setTexture:before_.historyFrames atIndex:kHistoryFramesBeforeTexture];
        dispatch(encoder, programs_.reuseLight, tracedWidth_, tracedHeight_);
    };
}

Chip::Work PreviewPasses::invertingReach() const {
    return [this](id<MTLComputeCommandEncoder> encoder) {
        bind(encoder);
        [encoder setTexture:now_.surfaces atIndex:kSurfacesTexture];
        [encoder setTexture:memory_->penumbraA atIndex:kPenumbraTexture];
        [encoder setTexture:memory_->reachA atIndex:kReachTexture];
        [encoder setTexture:memory_->reachB atIndex:kReachOutTexture];
        dispatch(encoder, programs_.reach, tracedWidth_, tracedHeight_);
    };
}

Chip::Work PreviewPasses::following() const {
    return [this](id<MTLComputeCommandEncoder> encoder) {
        bind(encoder);
        bindPictureBefore(encoder);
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
    const auto blurringThenPrinting = [this](id<MTLComputeCommandEncoder> encoder) {
        if (blur_) blurring()(encoder);
        printing(view_.sensor)(encoder);
    };
    pieces.push_back(Chip::instance().start(blurringThenPrinting, Chip::PieceKind::Preview));
    return pieces;
}

Chip::Work PreviewPasses::blurring() const {
    return [this](id<MTLComputeCommandEncoder> encoder) {
        const BlurMemory& memory = memory_->blur;
        bind(encoder);
        [encoder setBytes:&*blur_ length:sizeof *blur_ atIndex:kBlurBuffer];
        [encoder setTexture:scaler_ ? memory_->metalLightThenEnlarged : memory_->fineLight atIndex:kLightTexture];
        [encoder setTexture:memory_->fineDepth atIndex:kFineDepthTexture];
        [encoder setTexture:memory_->fineMotion atIndex:kFineMotionTexture];
        [encoder setTexture:memory.light atIndex:kBlurLightTexture];
        [encoder setTexture:memory.smear atIndex:kBlurSmearTexture];
        [encoder setTexture:memory.tiles atIndex:kBlurTilesTexture];
        [encoder setTexture:memory.tiles atIndex:kBlurTilesOutTexture];
        dispatch(encoder, programs_.prepareBlur, preview_.printSize.x, preview_.printSize.y);
        dispatch(encoder, programs_.widestBlurInTile, blur_->tiles.x, blur_->tiles.y);
        [encoder setTexture:memory_->metalLightThenEnlarged atIndex:kLightTexture];
        dispatch(encoder, programs_.blur, preview_.printSize.x, preview_.printSize.y);
    };
}

BloomGrid PreviewPasses::bloomGrid(int cellsPerCell) const {
    const simd::uint2 size = preview_.printSize;
    const double sharePrinted = static_cast<double>(size.x) / view_.width;
    const double nearCell = nearBloomCellPixels(view_.width, view_.height) * sharePrinted;
    const int nearCellPixels = std::max(kMinNearCellPixels, static_cast<int>(std::lround(nearCell)));
    return bloomGridOver(size.x, size.y, nearCellPixels * cellsPerCell);
}

CoarseLight PreviewPasses::coarseLight() const {
    const simd::uint2 size = preview_.printSize;
    const int cellPixels = static_cast<int>(bloomGrid(kNearCellsPerFarCell).cellPixels);
    return {static_cast<const float4*>(memory_->farBloom.contents), static_cast<int>(size.x), static_cast<int>(size.y), cellPixels};
}

Chip::Work PreviewPasses::printing(const Sensor& sensor) const {
    return [this, sensor](id<MTLComputeCommandEncoder> encoder) {
        const simd::uint2 size = preview_.printSize;
        const BloomGrid nearGrid = bloomGrid(1), farGrid = bloomGrid(kNearCellsPerFarCell);
        Preview toPrint = preview_;
        if (blur_) toPrint.enlargedPixelsAcrossPrintPixel = 1;
        bind(encoder);
        [encoder setBytes:&toPrint length:sizeof toPrint atIndex:kPreviewBuffer];
        [encoder setTexture:memory_->fineLight atIndex:kFineLightTexture];
        [encoder setTexture:scaler_ || blur_ ? memory_->metalLightThenEnlarged : memory_->fineLight atIndex:kLightTexture];
        [encoder setBytes:&nearGrid length:sizeof nearGrid atIndex:kNearGridBuffer];
        [encoder setBuffer:memory_->nearBloom offset:0 atIndex:kNearBloomBuffer];
        [encoder setBytes:&farGrid length:sizeof farGrid atIndex:kFarGridBuffer];
        [encoder setBuffer:memory_->farBloom offset:0 atIndex:kFarBloomBuffer];
        [encoder setBuffer:memory_->print offset:0 atIndex:kPrintBuffer];
        [encoder setBytes:&sensor length:sizeof sensor atIndex:kSensorBuffer];
        dispatch(encoder, programs_.averageNearCells, nearGrid.cells.x, nearGrid.cells.y);
        dispatch(encoder, programs_.averageFarCells, farGrid.cells.x, farGrid.cells.y);
        dispatch(encoder, changesPicture(sensor) ? programs_.developOfSensor : programs_.develop, size.x, size.y);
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

Outcome traceThenPrint(const PreviewPasses& passes) {
    const bool kStepsMayOverlap = true;
    std::vector<Chip::Piece> pieces = {
        Chip::instance().start(passes.tracing(), Chip::PieceKind::Preview, kStepsMayOverlap)};
    std::optional<EnlargingAtWork> enlarging;
    if (passes.usedScaler()) enlarging.emplace();
    for (const Chip::Piece& piece : passes.startPrinting()) pieces.push_back(piece);
    return finishAll(pieces) ? Outcome::Rendered : Outcome::ChipFailed;
}

Programs loadPrograms(bool forBentView) {
    Chip& chip = Chip::instance();
    Programs programs;
    programs.surfaces = chip.program(@"previewSurfaces", forBentView);
    programs.expose = chip.program(@"previewExpose", forBentView);
    programs.traceMoreLampRays = chip.program(@"previewMoreLampRays", forBentView);
    programs.traceSmallMetal = chip.program(@"previewTraceSmallMetal", forBentView);
    programs.follow = chip.program(@"previewFollow", forBentView);
    programs.gatherLamps = chip.program(@"previewGatherLamps", forBentView);
    programs.spreadReach = chip.program(@"previewSpreadReach", forBentView);
    programs.reach = chip.program(@"previewInverseReach", forBentView);
    programs.guide = chip.program(@"previewGuide", forBentView);
    programs.reuseLight = chip.program(@"previewReuseLight", forBentView);
    programs.smooth = chip.program(@"previewSmooth", forBentView);
    programs.compose = chip.program(@"previewCompose", forBentView);
    programs.reuseFineLamps = chip.program(@"previewReuseFineLamps", forBentView);
    programs.smoothFineLamps = chip.program(@"previewSmoothFineLamps", forBentView);
    programs.addFineLamps = chip.program(@"previewAddFineLamps", forBentView);
    programs.smoothSmallMetal = chip.program(@"previewSmoothSmallMetal", forBentView);
    programs.traceThinEdges = chip.program(@"previewTraceThinEdges", forBentView);
    programs.averageNearCells = chip.program(@"previewAverageNearCells", forBentView);
    programs.averageFarCells = chip.program(@"averageFarCells", forBentView);
    programs.develop = chip.program(@"previewDevelop", forBentView);
    programs.developOfSensor = chip.program(@"previewDevelopOfSensor", forBentView);
    return programs;
}

void Programs::loadBlur(bool forBentView) {
    if (blur || !whyNoBlur.empty()) return;
    Chip& chip = Chip::instance();
    prepareBlur = chip.program(@"previewPrepareBlur", forBentView, whyNoBlur);
    widestBlurInTile = chip.program(@"previewWidestBlurInTile", forBentView, whyNoBlur);
    blur = chip.program(@"previewBlur", forBentView, whyNoBlur);
}

}

struct MetalPreview::Implementation {
    std::optional<Programs> straight, bent;
    struct Pace {
        PreviewSize size;
        bool isTooSmallToEnlargeUntilStill = false;
    };
    Pace whenSharp, whenBlurred;
    RenderedPicture last;
    MotionScaler scaler;
    uint picturesRendered = 0;
    double tracedSamples = 0;
    AutomaticExposure exposure;
    std::string failure;

    const Programs& programsFor(bool bentView, bool withBlur);
    Pace& paceOf(const View& view) { return blurs(view) ? whenBlurred : whenSharp; }
    std::shared_ptr<PreviewMemory> memoryFor(const View& view) const;
    Outcome attempt(const std::shared_ptr<const World>& world, const View& view, const Settings& settings,
                    double scale, PreviewKind kind, const std::atomic<bool>* stop);
    bool expose(const PreviewPasses& passes, const View& view, bool isFirst);
};

const Programs& MetalPreview::Implementation::programsFor(bool bentView, bool withBlur) {
    std::optional<Programs>& programs = bentView ? bent : straight;
    if (!programs) programs = loadPrograms(bentView);
    if (withBlur) programs->loadBlur(bentView);
    return *programs;
}

std::shared_ptr<PreviewMemory> MetalPreview::Implementation::memoryFor(const View& view) const {
    const PreviewMemory* const known = last.memory.get();
    const simd::int2 size = maxPrintSize(view);
    if (known && known->maxPrintWidth == size.x && known->maxPrintHeight == size.y) return last.memory;
    return allocate(size.x, size.y);
}

bool MetalPreview::Implementation::expose(const PreviewPasses& passes, const View& view, bool isFirst) {
    exposure.hasSeen(view, passes.coarseLight());
    if (!isFirst) return true;
    Sensor sensor = view.sensor;
    sensor.exposure = exposure.times();
    return finishAll({Chip::instance().start(passes.printing(sensor), Chip::PieceKind::Preview)});
}

Outcome MetalPreview::Implementation::attempt(const std::shared_ptr<const World>& world, const View& asked,
                                              const Settings& settings, double scale, PreviewKind kind,
                                              const std::atomic<bool>* stop) {
    View view = asked;
    const bool isExposedByItself = isAutomatic(view.automatic);
    const std::optional<float> exposureTimes = exposure.forPicture(view);
    if (isExposedByItself) view.sensor.exposure = exposureTimes.value_or(1.0f);
    const Programs& programs = programsFor(view.isBent, blurs(view));
    if (last.view.isBent != view.isBent) last = {};
    const double startedMs = nowMs();
    const std::shared_ptr<PreviewMemory> memory = memoryFor(view);
    const std::string& whyNoPicture = Chip::instance().whyUnavailable(view.isBent);
    const std::string& whyUnavailable = whyNoPicture.empty() && blurs(view) ? programs.whyNoBlur : whyNoPicture;
    const bool hasRoom = memory && (!blurs(view) || addBlurMemory(*memory));
    if (!whyUnavailable.empty() || !hasRoom) {
        failure = whyUnavailable.empty() ? "the graphics chip has no room for the picture" : whyUnavailable;
        return Outcome::ChipFailed;
    }
    const bool isMoving = kind == PreviewKind::WhileMoving;
    const bool isBeingResized = isMoving && memory != last.memory;
    if (isBeingResized) {
        scaler = {};
    } else {
        scaler.startMakingInBackground(memory->enlargedWidth(), memory->enlargedHeight());
    }
    if (!isMoving) whenSharp.isTooSmallToEnlargeUntilStill = whenBlurred.isTooSmallToEnlargeUntilStill = false;
    Pace& pace = paceOf(view);
    const id<MTLFXTemporalScaler> madeScaler =
        pace.isTooSmallToEnlargeUntilStill || world->thingCount() > kMaxFollowedThings
            ? nil
            : scaler.madeFor(memory->enlargedWidth(), memory->enlargedHeight());
    const PreviewPasses passes(programs, *world, view, settings, scale, kind, picturesRendered, memory, madeScaler, last);
    pace.isTooSmallToEnlargeUntilStill = pace.isTooSmallToEnlargeUntilStill || passes.usedScaler() != madeScaler;
    const Chip::ThingsOnChip& things = passes.things();
    if (!things.structure) return Outcome::ChipFailed;
    ++picturesRendered;
    const Outcome outcome = stop && *stop ? Outcome::Stopped : traceThenPrint(passes);
    [things.buildCommands waitUntilCompleted];
    if (things.buildCommands.status != MTLCommandBufferStatusCompleted) return Outcome::ChipFailed;
    if (outcome != Outcome::Rendered) return outcome;
    if (isExposedByItself && !expose(passes, view, !exposureTimes)) return Outcome::ChipFailed;

    if (isMoving) pace.size.learnCost(startedMs, 4.0 * passes.tracedWidth() * passes.tracedHeight());
    pace.size.finished();
    std::swap(memory->reusableOfLastPicture, memory->reusableOfNextPicture);
    tracedSamples = static_cast<double>(kSamples) * passes.tracedWidth() * passes.tracedHeight();
    last.width = passes.printWidth();
    last.height = passes.printHeight();
    last.memory = memory;
    last.scaler = passes.usedScaler();
    last.world = world;
    last.withTheseThings = passes.picturesWithTheseThings();
    last.view = view;
    last.placements = things.placements;
    return Outcome::Rendered;
}

MetalPreview::MetalPreview() : implementation_(std::make_unique<Implementation>()) {
    @autoreleasepool {
        implementation_->programsFor(false, false);
    }
}

MetalPreview::~MetalPreview() = default;

bool MetalPreview::render(const std::shared_ptr<const World>& world, const View& view, const Settings& settings,
                          double budgetMs, PreviewKind kind, const std::atomic<bool>* stop) {
    @autoreleasepool {
        implementation_->failure.clear();
        const double viewPixels = static_cast<double>(view.width) * view.height;
        PreviewSize& size = implementation_->paceOf(view).size;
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
View MetalPreview::asLastExposed(View view) const {
    if (!isAutomatic(view.automatic)) return view;
    view.sensor.exposure = implementation_->exposure.times();
    view.automatic = {};
    return view;
}
bool MetalPreview::exposureStillChanges() const { return implementation_->exposure.stillChanges(); }
double MetalPreview::tracedSamples() const { return implementation_->tracedSamples; }
const unsigned char* MetalPreview::bgra() const {
    return static_cast<const unsigned char*>(implementation_->last.memory->print.contents);
}

}
