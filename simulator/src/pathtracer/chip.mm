#include "chip.h"

#include <chrono>
#include <thread>
#include <algorithm>
#include <cstdlib>
#include <limits>

#include "film.h"
#include "reflection.h"
#include "room_photo.h"
#include "shader_source.h"

namespace pathtracer {

namespace {

MTLPrimitiveAccelerationStructureDescriptor* structureDescriptorOf(const Shape& shape, id<MTLBuffer> corners,
                                                                   id<MTLBuffer> indices) {
    MTLAccelerationStructureTriangleGeometryDescriptor* geometry =
        [MTLAccelerationStructureTriangleGeometryDescriptor descriptor];
    geometry.vertexBuffer = corners;
    geometry.vertexStride = sizeof(Corner);
    geometry.vertexFormat = MTLAttributeFormatFloat3;
    geometry.indexBuffer = indices;
    geometry.indexType = MTLIndexTypeUInt32;
    geometry.triangleCount = shape.triangleCount();
    geometry.opaque = YES;
    MTLPrimitiveAccelerationStructureDescriptor* descriptor = [MTLPrimitiveAccelerationStructureDescriptor descriptor];
    descriptor.geometryDescriptors = @[ geometry ];
    descriptor.usage = MTLAccelerationStructureUsagePreferFastIntersection;
    return descriptor;
}

MTLAccelerationStructureInstanceDescriptor instanceOf(const Placement& placement, size_t shapeIndex) {
    MTLAccelerationStructureInstanceDescriptor instance = {};
    for (int column = 0; column < 4; ++column) {
        for (int row = 0; row < 3; ++row) {
            instance.transformationMatrix.columns[column].elements[row] = placement.toWorld[row][column];
        }
    }
    instance.mask = 0xFF;
    instance.options =
        MTLAccelerationStructureInstanceOptionOpaque | MTLAccelerationStructureInstanceOptionDisableTriangleCulling;
    instance.accelerationStructureIndex = static_cast<uint32_t>(shapeIndex);
    return instance;
}

template <class Element>
id<MTLBuffer> newBufferWith(id<MTLDevice> device, const std::vector<Element>& elements) {
    const size_t bytes = std::max<size_t>(elements.size(), 1) * sizeof(Element);
    return [device newBufferWithBytes:elements.data() length:bytes options:MTLResourceStorageModeShared];
}

struct PiecesToLose {
    bool countsOnlyRefined;
    long first, last;
};

PiecesToLose parsePiecesToLose(const char* setting) {
    PiecesToLose pieces;
    pieces.countsOnlyRefined = *setting == 'r';
    const char* const range = pieces.countsOnlyRefined ? setting + 1 : setting;
    char* afterFirst = nullptr;
    pieces.first = std::strtol(range, &afterFirst, 10);
    pieces.last = pieces.first;
    if (*afterFirst == '-') pieces.last = std::atol(afterFirst + 1);
    if (*afterFirst == '+') pieces.last = std::numeric_limits<long>::max();
    return pieces;
}

bool waitUntilCompleted(id<MTLCommandBuffer> commands) {
    [commands commit];
    [commands waitUntilCompleted];
    return commands.status == MTLCommandBufferStatusCompleted;
}

}

double chipMsOf(id<MTLCommandBuffer> commands) { return (commands.GPUEndTime - commands.GPUStartTime) * 1000; }

BloomGrid bloomGridOver(int width, int height, int cellPixels) {
    const uint across = cellsToCover(width, cellPixels);
    const uint down = cellsToCover(height, cellPixels);
    return {simd::make_uint2(across, down), static_cast<uint>(cellPixels)};
}

bool SimulatedFailures::losesNextPiece(PieceKind kind) {
    const long piece = ++pieces_;
    const long refinedPiece = kind == PieceKind::Refined ? ++refinedPieces_ : 0;
    const char* setting = std::getenv("SO101_FAIL_METAL");
    if (!setting) return false;
    const PiecesToLose toLose = parsePiecesToLose(setting);
    if (toLose.countsOnlyRefined && kind != PieceKind::Refined) return false;
    const long number = toLose.countsOnlyRefined ? refinedPiece : piece;
    return number >= toLose.first && number <= toLose.last;
}

Chip& Chip::instance() {
    static Chip chip;
    return chip;
}

Chip::Chip() {
    if (std::getenv("SO101_NO_METAL")) {
        whyUnavailable_ = "SO101_NO_METAL is set";
        return;
    }
    device_ = MTLCreateSystemDefaultDevice();
    if (!device_ || !device_.supportsRaytracing || ![device_ supportsFamily:MTLGPUFamilyApple9]) {
        whyUnavailable_ = "this Mac's graphics chip has no ray tracing hardware";
        return;
    }
    queue_ = [device_ newCommandQueue];
    library_ = newLibrary(false);
    if (!library_) return;
    NSError* error = nil;
    MTLResidencySetDescriptor* residency = [MTLResidencySetDescriptor new];
    residency.label = @"The arm's shapes";
    shapesInMemory_ = [device_ newResidencySetWithDescriptor:residency error:&error];
    [queue_ addResidencySet:shapesInMemory_];
    residency.label = @"The photo of the room";
    photoInMemory_ = [device_ newResidencySetWithDescriptor:residency error:&error];
    [queue_ addResidencySet:photoInMemory_];
    padsInMemory_ = [device_ newResidencySetWithDescriptor:residency error:&error];
    [queue_ addResidencySet:padsInMemory_];
    coatReflectance_ = newBufferWith(device_, coatReflectanceTable());
}

id<MTLLibrary> Chip::newLibrary(bool forBentView) {
    MTLCompileOptions* options = [MTLCompileOptions new];
    options.languageVersion = MTLLanguageVersion4_0;
    // Not Fast: that assumes nothing is infinite or NaN, and drops the shaders' checks.
    options.mathMode = MTLMathModeRelaxed;
    // With a check inside the shaders instead, pictures of a straight view come out a little different.
    options.preprocessorMacros = @{@"BENT_VIEW" : forBentView ? @"1" : @"0"};
    NSError* error = nil;
    id<MTLLibrary> library = [device_ newLibraryWithSource:@(kShaderSource) options:options error:&error];
    if (!library) (forBentView ? whyBentIsUnavailable_ : whyUnavailable_) = std::string("the shaders do not compile: ") + error.localizedDescription.UTF8String;
    return library;
}

id<MTLBuffer> Chip::newBuffer(size_t bytes, MTLResourceOptions options) {
    const size_t kMinBytes = 16;
    return [device_ newBufferWithLength:std::max(bytes, kMinBytes) options:options];
}

id<MTLTexture> Chip::newPrivateTexture(MTLPixelFormat format, int width, int height) {
    MTLTextureDescriptor* descriptor = [MTLTextureDescriptor texture2DDescriptorWithPixelFormat:format
                                                                                          width:width
                                                                                         height:height
                                                                                      mipmapped:NO];
    descriptor.usage = MTLTextureUsageShaderRead | MTLTextureUsageShaderWrite;
    descriptor.storageMode = MTLStorageModePrivate;
    return [device_ newTextureWithDescriptor:descriptor];
}

id<MTLComputePipelineState> Chip::program(NSString* name, bool forBentView) {
    return program(name, forBentView, forBentView ? whyBentIsUnavailable_ : whyUnavailable_);
}

id<MTLComputePipelineState> Chip::program(NSString* name, bool forBentView, std::string& whyNot) {
    if (forBentView) {
        std::call_once(bentLibraryIsMade_, [&] {
            if (std::getenv("SO101_NO_BENT_METAL")) whyBentIsUnavailable_ = "SO101_NO_BENT_METAL is set";
            if (const char* const seconds = std::getenv("SO101_SLOW_BENT_METAL")) std::this_thread::sleep_for(std::chrono::duration<double>(std::atof(seconds)));
            if (whyUnavailable(true).empty()) bentLibrary_ = newLibrary(true);
        });
    }
    if (!whyUnavailable(forBentView).empty()) return nil;
    NSError* error = nil;
    id<MTLFunction> function = [forBentView ? bentLibrary_ : library_ newFunctionWithName:name];
    id<MTLComputePipelineState> program = nil;
    if (function) program = [device_ newComputePipelineStateWithFunction:function error:&error];
    if (!program) {
        whyNot = std::string("no program ") + name.UTF8String;
        if (error) whyNot += std::string(": ") + error.localizedDescription.UTF8String;
    }
    return program;
}

Chip::Piece Chip::start(const Work& work, PieceKind kind, bool stepsMayOverlap) {
    id<MTLCommandBuffer> commands = [queue_ commandBuffer];
    id<MTLComputeCommandEncoder> encoder =
        [commands computeCommandEncoderWithDispatchType:stepsMayOverlap ? MTLDispatchTypeConcurrent : MTLDispatchTypeSerial];
    work(encoder);
    [encoder endEncoding];
    const bool simulatesFailure = failures_.losesNextPiece(kind);
    if (!simulatesFailure) [commands commit];
    return {commands, simulatesFailure};
}

bool Chip::finish(const Piece& piece, double& ms) {
    if (piece.simulatesFailure) return false;
    [piece.commands waitUntilCompleted];
    ms += chipMsOf(piece.commands);
    if (piece.commands.status == MTLCommandBufferStatusCompleted) return true;
    NSLog(@"The graphics chip gave up: %@", piece.commands.error);
    return false;
}

bool Chip::runAll(const std::vector<Work>& works, PieceKind kind, double& ms) {
    std::vector<Piece> pieces;
    for (const Work& work : works) pieces.push_back(start(work, kind));
    bool allCompleted = true;
    for (const Piece& piece : pieces) {
        const bool completed = finish(piece, ms);
        allCompleted = allCompleted && completed;
    }
    return allCompleted;
}

void Chip::learnSpeed(double samples, double ms) {
    const double kTooShortToMeasureMs = 0.2;
    const double kMinSamplesPerMs = 1000;
    if (ms > kTooShortToMeasureMs) samplesPerMs_ = std::max(kMinSamplesPerMs, (samplesPerMs_ + samples / ms) / 2);
}

const Chip::ShapeOnChip& Chip::shapeOnChip(const Shape& shape) {
    const std::lock_guard<std::mutex> lock(shapesMutex_);
    return shapes_.at(&shape);
}

void Chip::forgetShapesLongUnused(const World& world) {
    const int kWorldsUntilChipIsSurelyDone = 200;
    for (auto& [shape, onChip] : shapes_) ++onChip.worldsSinceUsed;
    for (const std::shared_ptr<const Shape>& shape : world.shapes()) {
        const auto onChip = shapes_.find(shape.get());
        if (onChip != shapes_.end()) onChip->second.worldsSinceUsed = 0;
    }
    bool anyForgotten = false;
    for (auto entry = shapes_.begin(); entry != shapes_.end();) {
        const ShapeOnChip& onChip = entry->second;
        if (onChip.worldsSinceUsed <= kWorldsUntilChipIsSurelyDone) {
            ++entry;
            continue;
        }
        [shapesInMemory_ removeAllocation:onChip.triangles];
        [shapesInMemory_ removeAllocation:onChip.corners];
        [shapesInMemory_ removeAllocation:onChip.indices];
        entry = shapes_.erase(entry);
        anyForgotten = true;
    }
    if (anyForgotten) [shapesInMemory_ commit];
}

bool Chip::addNewShapes(const World& world) {
    const std::lock_guard<std::mutex> lock(shapesMutex_);
    forgetShapesLongUnused(world);
    std::vector<ShapeOnChip*> newShapes;
    for (const std::shared_ptr<const Shape>& shape : world.shapes()) {
        const auto [position, isNew] = shapes_.try_emplace(shape.get());
        if (!isNew) continue;
        ShapeOnChip& onChip = position->second;
        onChip.shape = shape;
        newShapes.push_back(&onChip);
    }
    if (newShapes.empty() || buildStructures(newShapes)) return true;
    for (const ShapeOnChip* onChip : newShapes) shapes_.erase(onChip->shape.get());
    return false;
}

bool Chip::buildStructures(const std::vector<ShapeOnChip*>& shapes) {
    if (failures_.losesNextPiece(PieceKind::Shapes)) return false;
    std::vector<id<MTLAccelerationStructure>> uncompacted;
    id<MTLCommandBuffer> commands = [queue_ commandBuffer];
    id<MTLAccelerationStructureCommandEncoder> encoder = [commands accelerationStructureCommandEncoder];
    for (ShapeOnChip* onChip : shapes) {
        onChip->corners = newBufferWith(device_, onChip->shape->corners());
        onChip->indices = newBufferWith(device_, onChip->shape->indices());
        MTLPrimitiveAccelerationStructureDescriptor* descriptor =
            structureDescriptorOf(*onChip->shape, onChip->corners, onChip->indices);
        const MTLAccelerationStructureSizes sizes = [device_ accelerationStructureSizesWithDescriptor:descriptor];
        uncompacted.push_back([device_ newAccelerationStructureWithSize:sizes.accelerationStructureSize]);
        [encoder buildAccelerationStructure:uncompacted.back()
                                 descriptor:descriptor
                              scratchBuffer:newBuffer(sizes.buildScratchBufferSize, MTLResourceStorageModePrivate)
                        scratchBufferOffset:0];
    }
    [encoder endEncoding];
    id<MTLBuffer> compactedSizes = newBuffer(shapes.size() * sizeof(uint32_t));
    encoder = [commands accelerationStructureCommandEncoder];
    for (size_t i = 0; i < shapes.size(); ++i) {
        [encoder writeCompactedAccelerationStructureSize:uncompacted[i]
                                                toBuffer:compactedSizes
                                                  offset:i * sizeof(uint32_t)];
    }
    [encoder endEncoding];
    if (!waitUntilCompleted(commands)) return false;

    const auto* sizes = static_cast<const uint32_t*>(compactedSizes.contents);
    commands = [queue_ commandBuffer];
    encoder = [commands accelerationStructureCommandEncoder];
    for (size_t i = 0; i < shapes.size(); ++i) {
        shapes[i]->triangles = [device_ newAccelerationStructureWithSize:sizes[i]];
        [encoder copyAndCompactAccelerationStructure:uncompacted[i] toAccelerationStructure:shapes[i]->triangles];
    }
    [encoder endEncoding];
    if (!waitUntilCompleted(commands)) return false;
    keepInMemory(shapes);
    return true;
}

void Chip::keepInMemory(const std::vector<ShapeOnChip*>& shapes) {
    for (const ShapeOnChip* onChip : shapes) {
        [shapesInMemory_ addAllocation:onChip->triangles];
        [shapesInMemory_ addAllocation:onChip->corners];
        [shapesInMemory_ addAllocation:onChip->indices];
    }
    [shapesInMemory_ commit];
    [shapesInMemory_ requestResidency];
}

void Chip::forgetPadsLongUnused() {
    const int kWorldsUntilForgotten = 200;
    bool anyForgotten = false;
    for (auto pad = pads_.begin(); pad != pads_.end();) {
        if (++(*pad)->worldsSinceUsed <= kWorldsUntilForgotten || pad->use_count() > 1) {
            ++pad;
            continue;
        }
        [padsInMemory_ removeAllocation:(*pad)->tiles];
        [padsInMemory_ removeAllocation:(*pad)->places];
        pad = pads_.erase(pad);
        anyForgotten = true;
    }
    if (anyForgotten) [padsInMemory_ commit];
}

// A pad that a picture still uses is never written to, or that picture would show marks that came later.
std::shared_ptr<Chip::PadOnChip> Chip::padOnChip(const drawing::PadPicture& picture) {
    const size_t count = picture.tiles.size();
    std::shared_ptr<PadOnChip> nearest;
    size_t fewestOther = count + 1;
    for (const std::shared_ptr<PadOnChip>& pad : pads_) {
        size_t others = 0;
        for (size_t i = 0; i < count; ++i) others += pad->shown[i] != picture.tiles[i];
        if ((pad.use_count() > 1 && others > 0) || others >= fewestOther) continue;
        nearest = pad;
        fewestOther = others;
    }
    if (!nearest) {
        nearest = std::make_shared<PadOnChip>();
        nearest->shown.resize(count);
        nearest->tiles = newBuffer(count * sizeof(drawing::Tile));
        nearest->places = newBuffer(count * sizeof(TileOfPaper));
        auto* const places = static_cast<TileOfPaper*>(nearest->places.contents);
        for (size_t i = 0; i < count; ++i) places[i].greys = reinterpret_cast<const uchar*>(nearest->tiles.gpuAddress + i * sizeof(drawing::Tile));
        [padsInMemory_ addAllocation:nearest->tiles];
        [padsInMemory_ addAllocation:nearest->places];
        [padsInMemory_ commit];
        [padsInMemory_ requestResidency];
        pads_.push_back(nearest);
    }
    auto* const tiles = static_cast<drawing::Tile*>(nearest->tiles.contents);
    for (size_t i = 0; i < count; ++i) {
        if (nearest->shown[i] == picture.tiles[i]) continue;
        tiles[i] = *picture.tiles[i];
        nearest->shown[i] = picture.tiles[i];
    }
    nearest->worldsSinceUsed = 0;
    return nearest;
}

Chip::ThingsOnChip Chip::arrange(const World& world) {
    if (!addNewShapes(world)) return {};
    const size_t count = world.thingCount();
    ThingsOnChip things;
    things.placements = newBuffer(count * sizeof(Placement));
    things.meshes = newBuffer(count * sizeof(MeshOnChip));
    id<MTLBuffer> instances = newBuffer(count * sizeof(MTLAccelerationStructureInstanceDescriptor));
    auto* placements = static_cast<Placement*>(things.placements.contents);
    auto* meshes = static_cast<MeshOnChip*>(things.meshes.contents);
    auto* instance = static_cast<MTLAccelerationStructureInstanceDescriptor*>(instances.contents);
    const std::lock_guard<std::mutex> lock(padsMutex_);
    forgetPadsLongUnused();
    for (size_t i = 0; i < count; ++i) {
        const ShapeOnChip& onChip = shapeOnChip(*world.shapes()[world.shapeOf(i)]);
        placements[i] = world.placement(i);
        if (const World::Drawn* const drawn = world.drawnOn(i)) {
            things.pads.push_back(padOnChip(*drawn->picture));
            placements[i].look.tilesOfPaper = reinterpret_cast<const TileOfPaper*>(things.pads.back()->places.gpuAddress);
        }
        meshes[i] = {onChip.corners.gpuAddress, onChip.indices.gpuAddress, onChip.triangles.gpuResourceID};
        instance[i] = instanceOf(world.placement(i), world.shapeOf(i));
    }
    NSMutableArray<id<MTLAccelerationStructure>>* shapeStructures = [NSMutableArray array];
    for (const auto& shape : world.shapes()) [shapeStructures addObject:shapeOnChip(*shape).triangles];
    MTLInstanceAccelerationStructureDescriptor* descriptor = [MTLInstanceAccelerationStructureDescriptor descriptor];
    descriptor.instancedAccelerationStructures = shapeStructures;
    descriptor.instanceCount = count;
    descriptor.instanceDescriptorBuffer = instances;
    descriptor.usage = MTLAccelerationStructureUsagePreferFastIntersection;
    const MTLAccelerationStructureSizes sizes = [device_ accelerationStructureSizesWithDescriptor:descriptor];
    things.structure = [device_ newAccelerationStructureWithSize:sizes.accelerationStructureSize];
    things.buildCommands = [queue_ commandBuffer];
    id<MTLAccelerationStructureCommandEncoder> encoder = [things.buildCommands accelerationStructureCommandEncoder];
    [encoder buildAccelerationStructure:things.structure
                             descriptor:descriptor
                          scratchBuffer:newBuffer(sizes.buildScratchBufferSize, MTLResourceStorageModePrivate)
                    scratchBufferOffset:0];
    [encoder endEncoding];
    [things.buildCommands commit];
    return things;
}

void Chip::bindRoom(id<MTLComputeCommandEncoder> encoder, const Room& room) {
    Room onChip = room;
    if (room.hasPhoto) {
        const std::lock_guard<std::mutex> lock(photoMutex_);
        if (!photoTexels_) {
            photoTexels_ = [device_ newBufferWithBytes:room.photoTexels
                                                length:photoTexelCountOf(room) * sizeof(uint)
                                               options:MTLResourceStorageModeShared];
            [photoInMemory_ addAllocation:photoTexels_];
            [photoInMemory_ commit];
            [photoInMemory_ requestResidency];
        }
        onChip.photoTexels = reinterpret_cast<const uint*>(photoTexels_.gpuAddress);
    }
    [encoder setBytes:&onChip length:sizeof onChip atIndex:kRoomBuffer];
}

}
