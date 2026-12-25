#include "metal_exposure.h"

#include <algorithm>
#include <chrono>
#include <cstdlib>
#include <cstring>
#include <functional>
#include <map>
#include <mutex>
#include <numeric>
#include <thread>

#import <Foundation/Foundation.h>
#import <Metal/Metal.h>

#include "shader_source.h"

namespace pathtracer {

namespace {

const uint32_t kTile = 16;
const uint32_t kFewestSamples = 64, kMostSamples = 16384;  // without the filter, as in exposure.cpp
// With the filter: so many samples for every pixel, with a look at the picture after half of them, and then more for those that ask for
// it, until hardly any does. The caps are so many samples for one pixel, and so many rounds of asking.
const uint32_t kFirstSamples = 16, kMostAsked = 2048;
const int kMostRounds = 12;
const uint32_t kArea = 32;  // as in trace.metal
const float kMargin = 0.8f;  // the filter also blurs a little, which two pictures by the same filter do not show
const uint32_t kBlock = 8, kMostBlocks = 1 << 17;  // the first as in trace.metal; the other: in one piece of work
// The chip draws the whole screen as well. So it gets the work in pieces of about so many milliseconds, and a little time after each.
const double kPiece = 5, kGap = 1;

// As in trace.metal.
struct Mesh {
    uint64_t corners, indices;
    MTLResourceID triangles;
};
struct Shot {
    uint32_t width, height;
    uint32_t firstSample, samples;
    uint32_t seed;
    int32_t mostBounces;
    uint32_t tilesAcross;
    int32_t order;
};
struct Filter {
    uint32_t width, height;
    int32_t step;
    float strictness;
    int32_t scattered;
};
struct Asking {
    uint32_t width, height, areasAcross, areasDown;
    float allowed;
    uint32_t most;
};
struct Area {
    float error, samples, share;
};
struct Glow {
    simd::uint2 cells;
    uint32_t cell;
};
struct RayAnswer {
    float away, u, v;
    int32_t thing;
    uint32_t triangle, blocked;
};

// A shape in the chip's memory, and the structure in which its hardware looks for triangles.
struct Made {
    std::shared_ptr<const Shape> shape;  // held on to, so that no other can come to have its address
    id<MTLBuffer> corners, indices;
    id<MTLAccelerationStructure> triangles;
};

// The paper a picture is taken on: everything that depends on its size alone. Used again for the next picture.
struct Canvas {
    int width = 0, height = 0;
    id<MTLBuffer> pixels, counts, tiles, noise, areas, lost, wanted, rows, list, length, sums, nearGlow, farGlow, print;
    id<MTLTexture> matte[3], rest[3], shape, light, before;
};

double msOf(id<MTLCommandBuffer> work) { return (work.GPUEndTime - work.GPUStartTime) * 1000; }

// What stays from one picture to the next.
class Chip {
public:
    static Chip& instance() {
        static Chip chip;
        return chip;
    }

    id<MTLDevice> device;
    id<MTLCommandQueue> queue;
    id<MTLComputePipelineState> expose, exposeListed, addListed, judge, measureError, keepLight, measureSpread, shareOut, askForMore, listWanted;
    id<MTLComputePipelineState> sortLight, smooth, joinLight, rawLight, blurPixels, blurAgain, develop, intersectAll;
    id<MTLResidencySet> shapesInMemory;
    id<MTLBuffer> gloss;
    std::string why;  // empty if all is well
    double pathsInMs = 100000;  // about how many it can do; found out as it goes

    id<MTLBuffer> buffer(size_t bytes, MTLResourceOptions options = MTLResourceStorageModeShared) {
        return [device newBufferWithLength:std::max<size_t>(bytes, 16) options:options];
    }

    // Hands one piece of work to the chip. For trying out what happens when the chip gives up: SO101_FAIL_METAL=7 loses the seventh
    // piece, and 7+ that and all after it.
    using Work = std::function<void(id<MTLComputeCommandEncoder>)>;
    struct Piece {
        id<MTLCommandBuffer> buffer;
        bool lost;
    };
    Piece begin(const Work& work) {
        id<MTLCommandBuffer> buffer = [queue commandBuffer];
        id<MTLComputeCommandEncoder> encoder = [buffer computeCommandEncoder];
        work(encoder);
        [encoder endEncoding];
        static const char* const fails = std::getenv("SO101_FAIL_METAL");
        const long number = ++pieces_, first = fails ? std::atol(fails) : 0;
        const bool lost = fails && (number == first || (number > first && std::strchr(fails, '+')));
        if (!lost) [buffer commit];
        return {buffer, lost};
    }
    // Waits for it. False if the chip gave up on it: whatever it was to write may then be half written.
    bool finish(const Piece& piece, double& ms) {
        if (piece.lost) return false;
        [piece.buffer waitUntilCompleted];
        ms += msOf(piece.buffer);
        if (piece.buffer.status == MTLCommandBufferStatusCompleted) return true;
        NSLog(@"The graphics chip gave up: %@", piece.buffer.error);
        return false;
    }

    // The shapes of `world` that are new are taken in, all at once.
    void take(const World& world) {
        const std::lock_guard<std::mutex> lock(mutex_);
        std::vector<Made*> fresh;
        for (const std::shared_ptr<const Shape>& shape : world.shapes()) {
            const auto [at, isNew] = shapes_.try_emplace(shape.get());
            if (!isNew) continue;
            at->second.shape = shape;
            fresh.push_back(&at->second);
        }
        if (!fresh.empty()) build(fresh);
    }
    const Made& of(const Shape& shape) {
        const std::lock_guard<std::mutex> lock(mutex_);
        return shapes_.at(&shape);
    }

    // Where the things of a world stand, for the hardware.
    struct Things {
        id<MTLAccelerationStructure> structure;
        id<MTLBuffer> placements, meshes;
        id<MTLCommandBuffer> made;
    };
    Things arrange(const World& world) {
        take(world);
        const size_t count = world.thingCount();
        NSMutableArray<id<MTLAccelerationStructure>>* structures = [NSMutableArray array];
        for (const auto& shape : world.shapes()) [structures addObject:of(*shape).triangles];
        id<MTLBuffer> descriptors = buffer(count * sizeof(MTLAccelerationStructureInstanceDescriptor));
        Things things;
        things.placements = buffer(count * sizeof(Placement));
        things.meshes = buffer(count * sizeof(Mesh));
        auto* descriptor = static_cast<MTLAccelerationStructureInstanceDescriptor*>(descriptors.contents);
        for (size_t i = 0; i < count; ++i) {
            const Placement& placement = world.placement(i);
            static_cast<Placement*>(things.placements.contents)[i] = placement;
            const Made& made = of(*world.shapes()[world.shapeOf(i)]);
            static_cast<Mesh*>(things.meshes.contents)[i] = {made.corners.gpuAddress, made.indices.gpuAddress, made.triangles.gpuResourceID};
            descriptor[i] = {};
            for (int column = 0; column < 4; ++column) {
                for (int row = 0; row < 3; ++row) descriptor[i].transformationMatrix.columns[column].elements[row] = placement.toWorld[row][column];
            }
            descriptor[i].mask = 0xFF;
            descriptor[i].options = MTLAccelerationStructureInstanceOptionOpaque | MTLAccelerationStructureInstanceOptionDisableTriangleCulling;
            descriptor[i].accelerationStructureIndex = static_cast<uint32_t>(world.shapeOf(i));
        }
        MTLInstanceAccelerationStructureDescriptor* plan = [MTLInstanceAccelerationStructureDescriptor descriptor];
        plan.instancedAccelerationStructures = structures;
        plan.instanceCount = count;
        plan.instanceDescriptorBuffer = descriptors;
        plan.usage = MTLAccelerationStructureUsagePreferFastIntersection;
        const MTLAccelerationStructureSizes sizes = [device accelerationStructureSizesWithDescriptor:plan];
        things.structure = [device newAccelerationStructureWithSize:sizes.accelerationStructureSize];
        id<MTLCommandBuffer> work = [queue commandBuffer];
        id<MTLAccelerationStructureCommandEncoder> encoder = [work accelerationStructureCommandEncoder];
        [encoder buildAccelerationStructure:things.structure descriptor:plan scratchBuffer:buffer(sizes.buildScratchBufferSize, MTLResourceStorageModePrivate)
                        scratchBufferOffset:0];
        [encoder endEncoding];
        [work commit];
        things.made = work;
        return things;
    }

    Canvas canvas(int width, int height) {
        {
            const std::lock_guard<std::mutex> lock(mutex_);
            const auto known = std::find_if(spare_.begin(), spare_.end(), [&](const Canvas& c) { return c.width == width && c.height == height; });
            if (known != spare_.end()) {
                Canvas canvas = *known;
                spare_.erase(known);
                return canvas;
            }
        }
        const size_t pixels = static_cast<size_t>(width) * height, tiles = static_cast<size_t>((width + kTile - 1) / kTile) * ((height + kTile - 1) / kTile);
        Canvas canvas;
        canvas.width = width, canvas.height = height;
        canvas.pixels = buffer(pixels * 4 * sizeof(float4), MTLResourceStorageModePrivate);
        canvas.counts = buffer(pixels * sizeof(float));
        canvas.tiles = buffer(tiles * sizeof(uint32_t)), canvas.noise = buffer(tiles * sizeof(float));
        canvas.areas = buffer(((width + kArea - 1) / kArea) * ((height + kArea - 1) / kArea) * sizeof(Area));
        canvas.lost = buffer(64 * 64 * sizeof(uint32_t));
        canvas.list = buffer(std::max(pixels, static_cast<size_t>(width) * kMostAsked / kBlock) * sizeof(uint32_t), MTLResourceStorageModePrivate);
        canvas.length = buffer(sizeof(uint32_t)), canvas.sums = buffer(kMostBlocks * 4 * sizeof(float4), MTLResourceStorageModePrivate);
        canvas.wanted = buffer(pixels * sizeof(uint16_t), MTLResourceStorageModePrivate), canvas.rows = buffer(height * sizeof(uint32_t));
        canvas.nearGlow = buffer((width / 16 + 1) * (height / 16 + 1) * sizeof(float4), MTLResourceStorageModePrivate);
        canvas.farGlow = buffer((width / 64 + 1) * (height / 64 + 1) * sizeof(float4), MTLResourceStorageModePrivate);
        canvas.print = buffer(pixels * 3);
        auto texture = [&](MTLPixelFormat format) {
            MTLTextureDescriptor* plan = [MTLTextureDescriptor texture2DDescriptorWithPixelFormat:format width:width height:height mipmapped:NO];
            plan.usage = MTLTextureUsageShaderRead | MTLTextureUsageShaderWrite;
            plan.storageMode = MTLStorageModePrivate;
            return [device newTextureWithDescriptor:plan];
        };
        for (int i = 0; i < 3; ++i) canvas.matte[i] = texture(MTLPixelFormatRGBA16Float), canvas.rest[i] = texture(MTLPixelFormatRGBA16Float);
        canvas.shape = texture(MTLPixelFormatRGBA32Float), canvas.light = texture(MTLPixelFormatRGBA32Float);
        canvas.before = texture(MTLPixelFormatRGBA16Float);
        return canvas;
    }
    void giveBack(const Canvas& canvas) {
        const std::lock_guard<std::mutex> lock(mutex_);
        spare_.push_back(canvas);
        if (spare_.size() > 3) spare_.erase(spare_.begin());
    }

private:
    Chip() {
        if (std::getenv("SO101_NO_METAL")) {
            why = "SO101_NO_METAL is set";
            return;
        }
        device = MTLCreateSystemDefaultDevice();
        if (!device || !device.supportsRaytracing || ![device supportsFamily:MTLGPUFamilyApple9]) {
            why = "this Mac's graphics chip has no ray tracing hardware";
            return;
        }
        queue = [device newCommandQueue];
        MTLCompileOptions* options = [MTLCompileOptions new];
        options.languageVersion = MTLLanguageVersion4_0;
        options.mathMode = MTLMathModeRelaxed;  // Fast would let it assume that nothing is ever infinite or not a number
        NSError* error = nil;
        id<MTLLibrary> library = [device newLibraryWithSource:@(kShaderSource) options:options error:&error];
        if (!library) {
            why = std::string("the shaders do not compile: ") + error.localizedDescription.UTF8String;
            return;
        }
        auto program = [&](NSString* name) -> id<MTLComputePipelineState> {
            id<MTLFunction> function = [library newFunctionWithName:name];
            id<MTLComputePipelineState> made = function ? [device newComputePipelineStateWithFunction:function error:&error] : nil;
            if (!made) why = std::string("no program ") + name.UTF8String + (error ? std::string(": ") + error.localizedDescription.UTF8String : "");
            return made;
        };
        expose = program(@"expose"), judge = program(@"judge"), intersectAll = program(@"intersectAll");
        exposeListed = program(@"exposeListed"), addListed = program(@"addListed"), askForMore = program(@"askForMore"), listWanted = program(@"listWanted");
        measureSpread = program(@"measureSpread"), shareOut = program(@"shareOut"), measureError = program(@"measureError"), keepLight = program(@"keepLight");
        sortLight = program(@"sortLight"), smooth = program(@"smooth"), joinLight = program(@"joinLight"), rawLight = program(@"rawLight");
        blurPixels = program(@"blurPixels"), blurAgain = program(@"blurAgain"), develop = program(@"develop");
        if (!why.empty()) return;
        MTLResidencySetDescriptor* plan = [MTLResidencySetDescriptor new];
        plan.label = @"The arm's shapes";
        shapesInMemory = [device newResidencySetWithDescriptor:plan error:&error];
        [queue addResidencySet:shapesInMemory];
        const std::vector<float2>& table = glossTable();
        gloss = [device newBufferWithBytes:table.data() length:table.size() * sizeof(float2) options:MTLResourceStorageModeShared];
    }

    void build(const std::vector<Made*>& fresh) {
        std::vector<id<MTLAccelerationStructure>> rough;
        std::vector<MTLPrimitiveAccelerationStructureDescriptor*> plans;
        id<MTLBuffer> sizes = buffer(fresh.size() * sizeof(uint32_t));
        id<MTLCommandBuffer> work = [queue commandBuffer];
        id<MTLAccelerationStructureCommandEncoder> encoder = [work accelerationStructureCommandEncoder];
        for (size_t i = 0; i < fresh.size(); ++i) {
            Made& made = *fresh[i];
            const std::vector<Corner>& corners = made.shape->corners();
            const std::vector<uint32_t>& indices = made.shape->indices();
            made.corners = [device newBufferWithBytes:corners.data() length:std::max<size_t>(corners.size(), 1) * sizeof(Corner) options:MTLResourceStorageModeShared];
            made.indices = [device newBufferWithBytes:indices.data() length:std::max<size_t>(indices.size(), 1) * sizeof(uint32_t) options:MTLResourceStorageModeShared];
            MTLAccelerationStructureTriangleGeometryDescriptor* geometry = [MTLAccelerationStructureTriangleGeometryDescriptor descriptor];
            geometry.vertexBuffer = made.corners;
            geometry.vertexStride = sizeof(Corner);
            geometry.vertexFormat = MTLAttributeFormatFloat3;
            geometry.indexBuffer = made.indices;
            geometry.indexType = MTLIndexTypeUInt32;
            geometry.triangleCount = made.shape->triangleCount();
            geometry.opaque = YES;
            MTLPrimitiveAccelerationStructureDescriptor* plan = [MTLPrimitiveAccelerationStructureDescriptor descriptor];
            plan.geometryDescriptors = @[ geometry ];
            plan.usage = MTLAccelerationStructureUsagePreferFastIntersection;
            plans.push_back(plan);
            const MTLAccelerationStructureSizes needed = [device accelerationStructureSizesWithDescriptor:plan];
            rough.push_back([device newAccelerationStructureWithSize:needed.accelerationStructureSize]);
            [encoder buildAccelerationStructure:rough[i] descriptor:plan
                                  scratchBuffer:buffer(needed.buildScratchBufferSize, MTLResourceStorageModePrivate) scratchBufferOffset:0];
        }
        [encoder endEncoding];
        encoder = [work accelerationStructureCommandEncoder];
        for (size_t i = 0; i < fresh.size(); ++i) {
            [encoder writeCompactedAccelerationStructureSize:rough[i] toBuffer:sizes offset:i * sizeof(uint32_t)];
        }
        [encoder endEncoding];
        [work commit];
        [work waitUntilCompleted];
        work = [queue commandBuffer];
        encoder = [work accelerationStructureCommandEncoder];
        for (size_t i = 0; i < fresh.size(); ++i) {
            fresh[i]->triangles = [device newAccelerationStructureWithSize:static_cast<uint32_t*>(sizes.contents)[i]];
            [encoder copyAndCompactAccelerationStructure:rough[i] toAccelerationStructure:fresh[i]->triangles];
            [shapesInMemory addAllocation:fresh[i]->triangles];
            [shapesInMemory addAllocation:fresh[i]->corners];
            [shapesInMemory addAllocation:fresh[i]->indices];
        }
        [encoder endEncoding];
        [work commit];
        [shapesInMemory commit];
        [shapesInMemory requestResidency];
        [work waitUntilCompleted];
        if (work.status != MTLCommandBufferStatusCompleted) why = "the graphics chip did not take in the arm's shapes";
    }

    std::mutex mutex_;
    std::map<const Shape*, Made> shapes_;
    std::vector<Canvas> spare_;
    std::atomic<long> pieces_{0};
};

}

struct MetalExposure::Insides {
    std::shared_ptr<const World> world;
    View view;
    Settings settings;
    Chip::Things things;
    Canvas canvas;
    uint32_t tilesAcross, tilesDown;
    std::vector<uint32_t> unclean;            // tiles
    uint32_t samples = 0, next = 0;           // in each pixel of those, and once the pass being made is through
    size_t tilesDone = 0;                     // of the unclean ones, in this pass
    int rowsListed = 0;                       // how far down the wishes of this round have got onto the list
    uint32_t listed = 0, listDone = 0;        // pieces of work on it
    double wanted = 0;                        // samples, in this round
    double paths = 0;                         // in all pixels together
    double gathered = -1;                     // how many of those the light in canvas.light was made from
    int rounds = 0;                           // of asking for more
    bool done = false;
    float worst = 255;
    Times times;
    int failures = 0;
    std::string failure;  // why this cannot go on

    // Back to the white paper.
    void begin() {
        unclean.resize(static_cast<size_t>(tilesAcross) * tilesDown);
        std::iota(unclean.begin(), unclean.end(), 0u);
        samples = next = listed = listDone = 0, tilesDone = 0, paths = 0, gathered = -1, rounds = 0, rowsListed = view.height;
        std::memset(canvas.areas.contents, 0, canvas.areas.length);
        std::memset(canvas.lost.contents, 0, canvas.lost.length);
    }

    // The chip gave up on a piece of work, and nobody knows what of it is in the picture. So it is begun afresh, once.
    void fail() {
        begin();
        if (++failures < 2) return;
        failure = "the graphics chip gave up twice";
        done = true;
    }
    // Several pieces of work that need each other, one after the other.
    bool run(const std::vector<Chip::Work>& works, double& ms) const {
        Chip& chip = Chip::instance();
        std::vector<Chip::Piece> pieces;
        for (const Chip::Work& work : works) pieces.push_back(chip.begin(work));
        bool good = true;
        for (const Chip::Piece& piece : pieces) good = chip.finish(piece, ms) && good;
        return good;
    }
    // One that is `paths` paths, and a rest for the chip.
    bool trace(double paths, const Chip::Work& work) {
        Chip& chip = Chip::instance();
        double ms = 0;
        if (!chip.finish(chip.begin(work), ms) || things.made.status != MTLCommandBufferStatusCompleted) return false;
        times.samples += ms;
        if (ms > 0.2) chip.pathsInMs = std::max(1000.0, (chip.pathsInMs + paths / ms) / 2);
        std::this_thread::sleep_for(std::chrono::duration<double, std::milli>(kGap));
        return true;
    }

    Shot shot(uint32_t first, uint32_t samples) const {
        return {static_cast<uint32_t>(view.width), static_cast<uint32_t>(view.height), first, samples, settings.seed, settings.mostBounces, tilesAcross,
                settings.evenly ? static_cast<int32_t>(orderFor(settings)) : -1};
    }

    void everyPixel(id<MTLComputeCommandEncoder> encoder, id<MTLComputePipelineState> program) const {
        [encoder setComputePipelineState:program];
        [encoder dispatchThreads:MTLSizeMake(view.width, view.height, 1) threadsPerThreadgroup:MTLSizeMake(16, 16, 1)];
    }

    void bindScene(id<MTLComputeCommandEncoder> encoder, const Shot& shot) const {
        [encoder setBytes:&shot length:sizeof shot atIndex:0];
        [encoder setBytes:&world->room length:sizeof(Room) atIndex:1];
        [encoder setBytes:&view length:sizeof view atIndex:2];
        [encoder setBuffer:Chip::instance().gloss offset:0 atIndex:3];
        [encoder setAccelerationStructure:things.structure atBufferIndex:4];
        [encoder setBuffer:things.placements offset:0 atIndex:5];
        [encoder setBuffer:things.meshes offset:0 atIndex:6];
        [encoder setBuffer:canvas.tiles offset:0 atIndex:7];
        [encoder setBuffer:canvas.pixels offset:0 atIndex:8];
        [encoder setBuffer:canvas.counts offset:0 atIndex:9];
        [encoder setBuffer:canvas.lost offset:0 atIndex:10];
    }

    Asking asking() const {
        return {static_cast<uint32_t>(view.width), static_cast<uint32_t>(view.height), (view.width + kArea - 1) / kArea, (view.height + kArea - 1) / kArea,
                settings.noise * kMargin, kMostAsked};
    }

    // Looks at the picture as it is now, and how far it is from the last time; `more`: and how many samples more each pixel needs.
    bool look(bool more) {
        Chip& chip = Chip::instance();
        if (!gather(times.samples)) return false;
        std::memset(canvas.rows.contents, 0, canvas.rows.length);
        return run({[&](id<MTLComputeCommandEncoder> encoder) {
            const Asking now = asking();
            const auto everyArea = [&](id<MTLComputePipelineState> program) {
                [encoder setComputePipelineState:program];
                [encoder dispatchThreads:MTLSizeMake(now.areasAcross, now.areasDown, 1) threadsPerThreadgroup:MTLSizeMake(8, 4, 1)];
            };
            bindPicture(encoder);
            [encoder setBytes:&now length:sizeof now atIndex:0];
            [encoder setBuffer:canvas.wanted offset:0 atIndex:1];
            [encoder setBuffer:canvas.rows offset:0 atIndex:2];
            [encoder setBuffer:canvas.areas offset:0 atIndex:3];
            const id<MTLTexture> used[] = {canvas.matte[kFiltered], canvas.rest[kFiltered], canvas.light, canvas.shape, canvas.before};
            [encoder setTextures:used withRange:NSMakeRange(0, 5)];
            everyArea(chip.measureError);
            everyPixel(encoder, chip.keepLight);
            if (!more) return;
            everyPixel(encoder, chip.measureSpread);
            everyArea(chip.shareOut);
            everyPixel(encoder, chip.askForMore);
        }}, times.samples);
    }

    // Finds out how many samples more each pixel needs.
    bool ask() {
        if (!look(true)) return false;
        const auto* rows = static_cast<const uint32_t*>(canvas.rows.contents);
        wanted = std::accumulate(rows, rows + view.height, 0.0) * kBlock;
        rowsListed = 0, listed = listDone = 0;
        return true;
    }

    // Fills the list anew with the wishes of the next rows. All of them get their turn, one listful after the other.
    bool list() {
        const auto* rows = static_cast<const uint32_t*>(canvas.rows.contents);
        const size_t room = canvas.list.length / sizeof(uint32_t);
        const int first = rowsListed;
        listed = listDone = 0;
        while (rowsListed < view.height && listed + rows[rowsListed] <= room) listed += rows[rowsListed++];
        if (listed == 0) return true;
        *static_cast<uint32_t*>(canvas.length.contents) = 0;
        return run({[&](id<MTLComputeCommandEncoder> encoder) {
            const Asking now = asking();
            bindPicture(encoder);
            [encoder setBytes:&now length:sizeof now atIndex:0];
            [encoder setBuffer:canvas.wanted offset:0 atIndex:1];
            [encoder setBuffer:canvas.list offset:0 atIndex:3];
            [encoder setBuffer:canvas.length offset:0 atIndex:4];
            [encoder setComputePipelineState:Chip::instance().listWanted];
            [encoder setBytes:&first length:sizeof first atIndex:5];
            [encoder dispatchThreads:MTLSizeMake(view.width, rowsListed - first, 1) threadsPerThreadgroup:MTLSizeMake(16, 16, 1)];
        }}, times.samples);
    }

    void bindPicture(id<MTLComputeCommandEncoder> encoder) const {
        const Shot now = shot(0, 0);
        [encoder setBytes:&now length:sizeof now atIndex:0];
        [encoder setBytes:&view length:sizeof view atIndex:2];
        [encoder setBuffer:canvas.pixels offset:0 atIndex:8];
        [encoder setBuffer:canvas.counts offset:0 atIndex:9];
        [encoder setTexture:canvas.light atIndex:2];
    }

    // From the samples to the light the picture is developed from, in canvas.light.
    bool gather(double& ms) {
        if (gathered == paths) return true;
        gathered = run(gathering(), ms) ? paths : -1;
        return gathered == paths;
    }
    std::vector<Chip::Work> gathering() const {
        Chip& chip = Chip::instance();
        if (settings.raw) return {[this, &chip](id<MTLComputeCommandEncoder> encoder) { bindPicture(encoder), everyPixel(encoder, chip.rawLight); }};
        // Twice. The first time only the noisy light itself can say which pixels are alike, and one that happens to be bright is left
        // out more often than one that happens to be dark, which makes the picture a little too dark. The second time the light is
        // averaged afresh, and the outcome of the first says who is alike.
        std::vector<Chip::Work> works;
        for (const bool again : {false, true}) {
            works.push_back([this, &chip](id<MTLComputeCommandEncoder> encoder) {
                bindPicture(encoder);
                const id<MTLTexture> used[] = {canvas.matte[0], canvas.rest[0], canvas.shape};
                [encoder setTextures:used withRange:NSMakeRange(0, 3)];
                everyPixel(encoder, chip.sortLight);
            });
            int from = 0;
            // The second time from wide to narrow, so that what pattern the wide steps leave is gone in the end.
            for (int step : again ? std::vector<int>{16, 8, 4, 2, 1} : std::vector<int>{1, 2, 4, 8, 16}) {
                const int to = (again ? kFiltered : kGuide) - from, like = again ? kGuide : from;
                works.push_back([=, &chip](id<MTLComputeCommandEncoder> encoder) {
                    bindPicture(encoder);
                    const Filter filter{static_cast<uint32_t>(view.width), static_cast<uint32_t>(view.height), step, again ? 4.0f : 3.0f,
                                        again && step > 1};
                    const id<MTLTexture> used[] = {canvas.matte[from], canvas.rest[from], canvas.shape, canvas.matte[to], canvas.rest[to],
                                                   canvas.matte[like], canvas.rest[like]};
                    [encoder setBytes:&filter length:sizeof filter atIndex:0];
                    [encoder setTextures:used withRange:NSMakeRange(0, 7)];
                    everyPixel(encoder, chip.smooth);
                });
                from = to;
            }
        }
        works.push_back([this, &chip](id<MTLComputeCommandEncoder> encoder) {
            bindPicture(encoder);
            const id<MTLTexture> used[] = {canvas.matte[kFiltered], canvas.rest[kFiltered], canvas.light};
            [encoder setTextures:used withRange:NSMakeRange(0, 3)];
            everyPixel(encoder, chip.joinLight);
        });
        return works;
    }
    static constexpr int kGuide = 1, kFiltered = 2;  // which of canvas.matte and canvas.rest holds what the first and the second time come to
};

bool MetalExposure::available(std::string* why) {
    const Chip& chip = Chip::instance();
    if (why) *why = chip.why;
    return chip.why.empty();
}

void MetalExposure::prepare(const World& world) { Chip::instance().take(world); }

MetalExposure::MetalExposure(std::shared_ptr<const World> world, const View& view, const Settings& settings) : insides_(new Insides) {
    @autoreleasepool {
        Chip& chip = Chip::instance();
        Insides& in = *insides_;
        in.world = std::move(world), in.view = view, in.settings = settings;
        in.things = chip.arrange(*in.world);
        in.tilesAcross = (view.width + kTile - 1) / kTile, in.tilesDown = (view.height + kTile - 1) / kTile;
        in.canvas = chip.canvas(view.width, view.height);
        if (chip.why.empty() && in.canvas.pixels && in.canvas.list && in.canvas.print && in.canvas.light) in.begin();
        else in.done = true, in.failure = chip.why.empty() ? "the graphics chip has no room for the picture" : chip.why;
    }
}

MetalExposure::~MetalExposure() { Chip::instance().giveBack(insides_->canvas); }

bool MetalExposure::expose(int samples, const std::atomic<bool>* stop) {
    Insides& in = *insides_;
    Chip& chip = Chip::instance();
    const bool fixed = in.settings.samples > 0, raw = in.settings.raw, judging = !fixed && raw;
    const uint32_t most = fixed ? static_cast<uint32_t>(in.settings.samples) : raw ? kMostSamples : kFirstSamples;
    if (in.done) return false;
    @autoreleasepool {
        if (in.samples < most) {  // so many for every pixel, or for every one in the unclean tiles
            const uint32_t half = kFirstSamples / 2;
            if (in.tilesDone == 0) in.next = std::min(in.samples + static_cast<uint32_t>(samples), !fixed && !raw && in.samples < half ? half : most);
            const uint32_t now = in.next - in.samples;
            std::copy(in.unclean.begin(), in.unclean.end(), static_cast<uint32_t*>(in.canvas.tiles.contents));
            while (in.tilesDone < in.unclean.size()) {
                if (stop && *stop) return true;
                const double each = kTile * kTile * now;
                const size_t count = std::min(in.unclean.size() - in.tilesDone, static_cast<size_t>(std::max(1.0, chip.pathsInMs * kPiece / each)));
                const bool good = in.trace(count * each, [&](id<MTLComputeCommandEncoder> encoder) {
                    in.bindScene(encoder, in.shot(in.samples, now));
                    [encoder setBuffer:in.canvas.tiles offset:in.tilesDone * sizeof(uint32_t) atIndex:7];
                    [encoder setComputePipelineState:chip.expose];
                    [encoder dispatchThreadgroups:MTLSizeMake(count, 1, 1) threadsPerThreadgroup:MTLSizeMake(kTile, kTile, 1)];
                });
                if (!good) {
                    in.fail();
                    return !in.done;
                }
                in.tilesDone += count;
            }
            for (uint32_t tile : in.unclean) {
                const int x = tile % in.tilesAcross * kTile, y = tile / in.tilesAcross * kTile;
                in.paths += static_cast<double>(std::min<int>(kTile, in.view.width - x)) * std::min<int>(kTile, in.view.height - y) * now;
            }
            in.samples = in.next, in.tilesDone = 0;
            if (!fixed && !raw && in.samples == half && !in.look(false)) {
                in.fail();
                return !in.done;
            }
            if (judging) {
                const bool good = in.run({[&](id<MTLComputeCommandEncoder> encoder) {
                    in.bindScene(encoder, in.shot(0, 0));
                    [encoder setComputePipelineState:chip.judge];
                    [encoder setBuffer:in.canvas.noise offset:0 atIndex:10];
                    [encoder setThreadgroupMemoryLength:32 * 2 * sizeof(float) atIndex:0];
                    [encoder dispatchThreadgroups:MTLSizeMake(in.unclean.size(), 1, 1) threadsPerThreadgroup:MTLSizeMake(kTile, kTile, 1)];
                }}, in.times.samples);
                if (!good) {
                    in.fail();
                    return !in.done;
                }
                const auto* noise = static_cast<const float*>(in.canvas.noise.contents);
                auto clean = [&](uint32_t tile) { return noise[tile] <= in.settings.noise; };
                if (in.samples >= kFewestSamples) in.unclean.erase(std::remove_if(in.unclean.begin(), in.unclean.end(), clean), in.unclean.end());
                in.worst = 0;
                for (uint32_t tile : in.unclean) in.worst = std::max(in.worst, noise[tile]);
            }
            in.done = in.unclean.empty() || (in.samples == most && (fixed || raw));
            return !in.done;
        }

        // And then more where the filter alone does not get it clean.
        if (in.listDone == in.listed && in.rowsListed == in.view.height && !in.ask()) {
            in.fail();
            return !in.done;
        }
        while (in.listDone < in.listed || in.rowsListed < in.view.height) {
            if (stop && *stop) return true;
            if (in.listDone == in.listed && !in.list()) {
                in.fail();
                return !in.done;
            }
            if (in.listed == 0) continue;
            const uint32_t count = std::min({in.listed - in.listDone, kMostBlocks, static_cast<uint32_t>(std::max(64.0, chip.pathsInMs * kPiece / kBlock))});
            const bool good = in.trace(static_cast<double>(count) * kBlock, [&](id<MTLComputeCommandEncoder> encoder) {
                in.bindScene(encoder, in.shot(0, 0));
                [encoder setBuffer:in.canvas.list offset:in.listDone * sizeof(uint32_t) atIndex:7];
                [encoder setBuffer:in.canvas.sums offset:0 atIndex:11];
                for (id<MTLComputePipelineState> program : {chip.exposeListed, chip.addListed}) {
                    [encoder setComputePipelineState:program];
                    [encoder dispatchThreads:MTLSizeMake(count, 1, 1) threadsPerThreadgroup:MTLSizeMake(64, 1, 1)];
                }
            });
            if (!good) {
                in.fail();
                return !in.done;
            }
            in.listDone += count;
            in.paths += static_cast<double>(count) * kBlock;
        }
        // Areas come to an end one by one. When all that is wanted is less than a hundredth of the samples there are, nobody could see it.
        const bool enough = in.wanted * 100 < in.paths;
        const auto* areas = static_cast<const Area*>(in.canvas.areas.contents);
        const float most = std::accumulate(areas, areas + in.canvas.areas.length / sizeof(Area), 0.0f, [](float sum, const Area& area) { return std::max(sum, area.error); });
        in.worst = in.settings.noise * (enough ? 1.0f : std::sqrt(most));
        in.done = ++in.rounds >= kMostRounds || enough;
    }
    return !in.done;
}

bool MetalExposure::done() const { return insides_->done; }

std::string MetalExposure::failure() const { return insides_->failure; }

float MetalExposure::noise() const { return insides_->worst; }

double MetalExposure::samplesPerPixel() const { return insides_->paths / (static_cast<double>(insides_->view.width) * insides_->view.height); }

long long MetalExposure::lost() const {
    const auto* lost = static_cast<const uint32_t*>(insides_->canvas.lost.contents);
    return std::accumulate(lost, lost + insides_->canvas.lost.length / sizeof(uint32_t), 0LL);
}

Picture MetalExposure::picture() const {
    const Insides& in = *insides_;
    const size_t pixels = static_cast<size_t>(in.view.width) * in.view.height;
    Picture picture{in.view.width, in.view.height, std::vector<float3>(pixels)};
    @autoreleasepool {
        Chip& chip = Chip::instance();
        id<MTLBuffer> read = chip.buffer(pixels * sizeof(float4));
        double ms = 0;
        if (!insides_->gather(ms) && !insides_->gather(ms)) return picture;
        id<MTLCommandBuffer> work = [chip.queue commandBuffer];
        id<MTLBlitCommandEncoder> copy = [work blitCommandEncoder];
        [copy copyFromTexture:in.canvas.light sourceSlice:0 sourceLevel:0 sourceOrigin:MTLOriginMake(0, 0, 0)
                   sourceSize:MTLSizeMake(in.view.width, in.view.height, 1) toBuffer:read destinationOffset:0
       destinationBytesPerRow:in.view.width * sizeof(float4) destinationBytesPerImage:0];
        [copy endEncoding];
        [work commit];
        [work waitUntilCompleted];
        const auto* light = static_cast<const float4*>(read.contents);
        for (size_t i = 0; i < pixels; ++i) picture.light[i] = light[i].xyz;
    }
    return picture;
}

std::vector<unsigned char> MetalExposure::print() {
    Insides& in = *insides_;
    if (!in.failure.empty()) return {};
    @autoreleasepool {
        Chip& chip = Chip::instance();
        // Studio draws small windows at twice their size, and there the glow reaches half as far.
        const uint32_t cell = static_cast<long>(in.view.width) * in.view.height <= 1500000 ? 16 : 32;
        const Chip::Work developing = [&](id<MTLComputeCommandEncoder> encoder) {
            auto glowOf = [&](uint32_t size) { return Glow{simd::make_uint2((in.view.width + size - 1) / size, (in.view.height + size - 1) / size), size}; };
            const Glow near = glowOf(cell), far = glowOf(cell * 4);
            [encoder setBytes:&near length:sizeof near atIndex:0];
            [encoder setBuffer:in.canvas.nearGlow offset:0 atIndex:1];
            [encoder setBytes:&far length:sizeof far atIndex:2];
            [encoder setBuffer:in.canvas.farGlow offset:0 atIndex:3];
            [encoder setBuffer:in.canvas.print offset:0 atIndex:4];
            [encoder setTexture:in.canvas.light atIndex:2];
            [encoder setComputePipelineState:chip.blurPixels];
            [encoder dispatchThreads:MTLSizeMake(near.cells.x, near.cells.y, 1) threadsPerThreadgroup:MTLSizeMake(8, 4, 1)];
            [encoder setComputePipelineState:chip.blurAgain];
            [encoder dispatchThreads:MTLSizeMake(far.cells.x, far.cells.y, 1) threadsPerThreadgroup:MTLSizeMake(8, 4, 1)];
            in.everyPixel(encoder, chip.develop);
        };
        // These read the samples but do not change them, so they can simply be tried again.
        for (int attempt = 0; attempt < 2; ++attempt) {
            in.times.filter = in.times.develop = 0;
            if (!in.gather(in.times.filter) || !in.run({developing}, in.times.develop)) continue;
            const auto* print = static_cast<const unsigned char*>(in.canvas.print.contents);
            return std::vector<unsigned char>(print, print + in.canvas.print.length);
        }
        in.failure = "the graphics chip gave up twice", in.done = true;
    }
    return {};
}

MetalExposure::Times MetalExposure::times() const { return insides_->times; }

std::vector<MetalExposure::RayHit> MetalExposure::intersect(const World& world, const std::vector<Ray>& rays) {
    std::vector<RayHit> hits(rays.size());
    if (rays.empty()) return hits;
    @autoreleasepool {
        Chip& chip = Chip::instance();
        const Chip::Things things = chip.arrange(world);
        id<MTLBuffer> asked = [chip.device newBufferWithBytes:rays.data() length:rays.size() * sizeof(Ray) options:MTLResourceStorageModeShared];
        id<MTLBuffer> answers = chip.buffer(rays.size() * sizeof(RayAnswer));
        id<MTLCommandBuffer> work = [chip.queue commandBuffer];
        id<MTLComputeCommandEncoder> encoder = [work computeCommandEncoder];
        [encoder setComputePipelineState:chip.intersectAll];
        [encoder setBuffer:asked offset:0 atIndex:0];
        [encoder setBuffer:answers offset:0 atIndex:1];
        [encoder setAccelerationStructure:things.structure atBufferIndex:4];
        [encoder dispatchThreads:MTLSizeMake(rays.size(), 1, 1) threadsPerThreadgroup:MTLSizeMake(64, 1, 1)];
        [encoder endEncoding];
        [work commit];
        [work waitUntilCompleted];
        const auto* answer = static_cast<const RayAnswer*>(answers.contents);
        for (size_t i = 0; i < rays.size(); ++i) {
            World::Hit& hit = hits[i].hit;
            hit.thing = answer[i].thing, hit.triangle = answer[i].triangle, hit.u = answer[i].u, hit.v = answer[i].v;
            hit.away = hit.thing < 0 ? kFar : answer[i].away;
            hits[i].blocked = answer[i].blocked;
        }
    }
    return hits;
}

}
