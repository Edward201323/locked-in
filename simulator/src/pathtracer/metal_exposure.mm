#include "metal_exposure.h"

#include <algorithm>
#include <cstdlib>
#include <map>
#include <mutex>
#include <numeric>

#import <Foundation/Foundation.h>
#import <Metal/Metal.h>

#include "shader_source.h"

namespace pathtracer {

namespace {

const uint32_t kTile = 16;
const float kCleanNoise = 1.0f;
const uint32_t kFewestSamples = 64, kMostSamples = 16384;

// As in trace.metal.
struct Mesh {
    uint64_t corners, indices;
};
struct Shot {
    uint32_t width, height;
    uint32_t firstSample, samples;
    uint32_t seed;
    int32_t mostBounces;
    uint32_t tilesAcross, unused;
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

// What stays from one picture to the next.
class Chip {
public:
    static Chip& instance() {
        static Chip chip;
        return chip;
    }

    id<MTLDevice> device;
    id<MTLCommandQueue> queue;
    id<MTLComputePipelineState> expose, judge, intersectAll;
    id<MTLResidencySet> shapesInMemory;
    id<MTLBuffer> gloss;
    std::string why;  // empty if all is well

    id<MTLBuffer> buffer(size_t bytes, MTLResourceOptions options = MTLResourceStorageModeShared) {
        return [device newBufferWithLength:std::max<size_t>(bytes, 16) options:options];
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
            static_cast<Mesh*>(things.meshes.contents)[i] = {made.corners.gpuAddress, made.indices.gpuAddress};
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
        return things;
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
    }

    std::mutex mutex_;
    std::map<const Shape*, Made> shapes_;
};

}

struct MetalExposure::Insides {
    std::shared_ptr<const World> world;
    View view;
    Settings settings;
    Chip::Things things;
    id<MTLBuffer> light, tiles, samples, noise, lost;
    uint32_t tilesAcross, tilesDown;
    std::vector<uint32_t> unclean;
    float worst = 255;

    void bind(id<MTLComputeCommandEncoder> encoder, const Shot& shot) const {
        [encoder setBytes:&shot length:sizeof shot atIndex:0];
        [encoder setBytes:&world->room length:sizeof(Room) atIndex:1];
        [encoder setBytes:&view length:sizeof view atIndex:2];
        [encoder setBuffer:Chip::instance().gloss offset:0 atIndex:3];
        [encoder setAccelerationStructure:things.structure atBufferIndex:4];
        [encoder setBuffer:things.placements offset:0 atIndex:5];
        [encoder setBuffer:things.meshes offset:0 atIndex:6];
        [encoder setBuffer:tiles offset:0 atIndex:7];
        [encoder setBuffer:light offset:0 atIndex:8];
    }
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
        const size_t pixels = static_cast<size_t>(view.width) * view.height;
        in.tilesAcross = (view.width + kTile - 1) / kTile, in.tilesDown = (view.height + kTile - 1) / kTile;
        const size_t tiles = static_cast<size_t>(in.tilesAcross) * in.tilesDown;
        in.light = chip.buffer(pixels * sizeof(float4));  // Metal clears new buffers
        in.tiles = chip.buffer(tiles * sizeof(uint32_t)), in.samples = chip.buffer(tiles * sizeof(uint32_t));
        in.noise = chip.buffer(tiles * sizeof(float)), in.lost = chip.buffer(tiles * 8 * sizeof(uint32_t));
        for (size_t i = 0; i < tiles; ++i) in.unclean.push_back(static_cast<uint32_t>(i));
    }
}

MetalExposure::~MetalExposure() = default;

bool MetalExposure::expose(int samples, const std::atomic<bool>* stop) {
    Insides& in = *insides_;
    if (in.unclean.empty()) return false;
    if (stop && *stop) return true;
    @autoreleasepool {
        Chip& chip = Chip::instance();
        auto* taken = static_cast<uint32_t*>(in.samples.contents);
        const uint32_t before = taken[in.unclean.front()];
        const uint32_t most = in.settings.samples > 0 ? static_cast<uint32_t>(in.settings.samples) : kMostSamples;
        const uint32_t now = std::min(before + static_cast<uint32_t>(samples), most);
        std::copy(in.unclean.begin(), in.unclean.end(), static_cast<uint32_t*>(in.tiles.contents));
        for (uint32_t tile : in.unclean) taken[tile] = now;
        const Shot shot{static_cast<uint32_t>(in.view.width), static_cast<uint32_t>(in.view.height), before, now - before, in.settings.seed,
                        in.settings.mostBounces, in.tilesAcross, 0};
        id<MTLCommandBuffer> work = [chip.queue commandBuffer];
        id<MTLComputeCommandEncoder> encoder = [work computeCommandEncoder];
        in.bind(encoder, shot);
        [encoder setBuffer:in.lost offset:0 atIndex:9];
        [encoder setComputePipelineState:chip.expose];
        [encoder dispatchThreadgroups:MTLSizeMake(in.unclean.size(), 1, 1) threadsPerThreadgroup:MTLSizeMake(kTile, kTile, 1)];
        const bool judging = in.settings.samples <= 0;
        if (judging) {
            [encoder setComputePipelineState:chip.judge];
            [encoder setBuffer:in.samples offset:0 atIndex:9];
            [encoder setBuffer:in.noise offset:0 atIndex:10];
            [encoder setThreadgroupMemoryLength:32 * 2 * sizeof(float) atIndex:0];
            [encoder dispatchThreadgroups:MTLSizeMake(in.unclean.size(), 1, 1) threadsPerThreadgroup:MTLSizeMake(kTile, kTile, 1)];
        }
        [encoder endEncoding];
        [work commit];
        [work waitUntilCompleted];
        if (work.error) NSLog(@"The graphics chip gave up: %@", work.error);
        if (now >= most) {
            in.unclean.clear();
        } else if (judging && now >= kFewestSamples) {
            const auto* noise = static_cast<const float*>(in.noise.contents);
            in.unclean.erase(std::remove_if(in.unclean.begin(), in.unclean.end(), [&](uint32_t tile) { return noise[tile] <= kCleanNoise; }), in.unclean.end());
        }
        in.worst = 0;
        if (judging) for (uint32_t tile : in.unclean) in.worst = std::max(in.worst, static_cast<const float*>(in.noise.contents)[tile]);
    }
    return !in.unclean.empty();
}

bool MetalExposure::done() const { return insides_->unclean.empty(); }

float MetalExposure::noise() const { return insides_->worst; }

long long MetalExposure::lost() const {
    const auto* lost = static_cast<const uint32_t*>(insides_->lost.contents);
    return std::accumulate(lost, lost + insides_->lost.length / sizeof(uint32_t), 0LL);
}

double MetalExposure::samplesPerPixel() const {
    const Insides& in = *insides_;
    double sum = 0;
    const auto* taken = static_cast<const uint32_t*>(in.samples.contents);
    for (uint32_t row = 0; row < in.tilesDown; ++row) {
        const double high = std::min<double>(kTile, in.view.height - row * kTile);
        for (uint32_t column = 0; column < in.tilesAcross; ++column) sum += taken[row * in.tilesAcross + column] * high * std::min<double>(kTile, in.view.width - column * kTile);
    }
    return sum / (static_cast<double>(in.view.width) * in.view.height);
}

Picture MetalExposure::picture() const {
    const Insides& in = *insides_;
    Picture picture{in.view.width, in.view.height, std::vector<float3>(static_cast<size_t>(in.view.width) * in.view.height)};
    const auto* light = static_cast<const float4*>(in.light.contents);
    const auto* taken = static_cast<const uint32_t*>(in.samples.contents);
    for (int y = 0; y < in.view.height; ++y) {
        for (int x = 0; x < in.view.width; ++x) {
            const size_t pixel = static_cast<size_t>(y) * in.view.width + x;
            picture.light[pixel] = light[pixel].xyz / static_cast<float>(std::max(taken[y / kTile * in.tilesAcross + x / kTile], 1u));
        }
    }
    return picture;
}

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
