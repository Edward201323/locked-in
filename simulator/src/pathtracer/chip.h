#pragma once

// What everything that works on the graphics chip shares. For Objective-C++ files only.

#include <algorithm>
#include <atomic>
#include <cstdlib>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#import <Foundation/Foundation.h>
#import <Metal/Metal.h>

#include "shader_source.h"
#include "world.h"

namespace pathtracer {

// As in trace.metal: where a thing's triangles are.
struct Mesh {
    uint64_t corners, indices;
    MTLResourceID triangles;
};
// A shape in the chip's memory, and the structure in which its hardware looks for triangles.
struct Made {
    std::shared_ptr<const Shape> shape;  // held on to, so that no other can come to have its address
    id<MTLBuffer> corners, indices;
    id<MTLAccelerationStructure> triangles;
};

inline double msOf(id<MTLCommandBuffer> work) { return (work.GPUEndTime - work.GPUStartTime) * 1000; }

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
    // piece, 7+ that and all after it, and 7-90 the seventh to the ninetieth and none after them. With an r before it, as in r1+, only the
    // pieces of refined pictures count and get lost; the previews go on.
    using Work = std::function<void(id<MTLComputeCommandEncoder>)>;
    struct Piece {
        id<MTLCommandBuffer> buffer;
        bool lost;
    };
    Piece begin(const Work& work, bool refined = false) {
        id<MTLCommandBuffer> buffer = [queue commandBuffer];
        id<MTLComputeCommandEncoder> encoder = [buffer computeCommandEncoder];
        work(encoder);
        [encoder endEncoding];
        const bool lost = losesNext(refined);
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

    // One of the programs in the shaders, by its name. If it is not there `why` says so.
    id<MTLComputePipelineState> program(NSString* name) {
        NSError* error = nil;
        id<MTLFunction> function = [library_ newFunctionWithName:name];
        id<MTLComputePipelineState> made = function ? [device newComputePipelineStateWithFunction:function error:&error] : nil;
        if (!made) why = std::string("no program ") + name.UTF8String + (error ? std::string(": ") + error.localizedDescription.UTF8String : "");
        return made;
    }

    // The shapes of `world` that are new are taken in, all at once. False if the chip gave up on that; the next time it is tried again.
    bool take(const World& world) {
        const std::lock_guard<std::mutex> lock(mutex_);
        std::vector<Made*> fresh;
        for (const std::shared_ptr<const Shape>& shape : world.shapes()) {
            const auto [at, isNew] = shapes_.try_emplace(shape.get());
            if (!isNew) continue;
            at->second.shape = shape;
            fresh.push_back(&at->second);
        }
        if (fresh.empty() || build(fresh)) return true;
        for (const Made* made : fresh) shapes_.erase(made->shape.get());
        return false;
    }
    const Made& of(const Shape& shape) {
        const std::lock_guard<std::mutex> lock(mutex_);
        return shapes_.at(&shape);
    }

    // Where the things of a world stand, for the hardware. Empty if the chip did not take in the shapes.
    struct Things {
        id<MTLAccelerationStructure> structure;
        id<MTLBuffer> placements, meshes;
        id<MTLCommandBuffer> made;
    };
    Things arrange(const World& world) {
        if (!take(world)) return {};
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
        library_ = [device newLibraryWithSource:@(kShaderSource) options:options error:&error];
        if (!library_) {
            why = std::string("the shaders do not compile: ") + error.localizedDescription.UTF8String;
            return;
        }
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

    bool losesNext(bool refined = false) {
        long number = ++pieces_;
        if (refined) ++refinedPieces_;
        const char* fails = std::getenv("SO101_FAIL_METAL");
        if (!fails) return false;
        if (*fails == 'r') {
            if (!refined) return false;
            ++fails, number = refinedPieces_;
        }
        char* rest = nullptr;
        const long first = std::strtol(fails, &rest, 10), last = *rest == '-' ? std::atol(rest + 1) : first;
        return number >= first && (number <= last || *rest == '+');
    }

    bool build(const std::vector<Made*>& fresh) {
        if (losesNext()) return false;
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
        if (work.status != MTLCommandBufferStatusCompleted) return false;
        work = [queue commandBuffer];
        encoder = [work accelerationStructureCommandEncoder];
        for (size_t i = 0; i < fresh.size(); ++i) {
            fresh[i]->triangles = [device newAccelerationStructureWithSize:static_cast<uint32_t*>(sizes.contents)[i]];
            [encoder copyAndCompactAccelerationStructure:rough[i] toAccelerationStructure:fresh[i]->triangles];
        }
        [encoder endEncoding];
        [work commit];
        [work waitUntilCompleted];
        if (work.status != MTLCommandBufferStatusCompleted) return false;
        for (const Made* made : fresh) {
            [shapesInMemory addAllocation:made->triangles];
            [shapesInMemory addAllocation:made->corners];
            [shapesInMemory addAllocation:made->indices];
        }
        [shapesInMemory commit];
        [shapesInMemory requestResidency];
        return true;
    }

    id<MTLLibrary> library_;
    std::mutex mutex_;
    std::map<const Shape*, Made> shapes_;
    std::atomic<long> pieces_{0}, refinedPieces_{0};
};

}
