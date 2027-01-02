#pragma once

#include <atomic>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#import <Foundation/Foundation.h>
#import <Metal/Metal.h>

#include "../drawing/pad_picture.h"
#include "shader_types.h"
#include "world.h"

namespace pathtracer {

const int kMaxAttempts = 2;
const char* const kGaveUpOnAllAttempts = "the graphics chip gave up twice";

double chipMsOf(id<MTLCommandBuffer> commands);
BloomGrid bloomGridOver(int width, int height, int cellPixels);

class SimulatedFailures {
public:
    enum class PieceKind { Preview, Refined, Shapes };
    bool losesNextPiece(PieceKind kind);

private:
    std::atomic<long> pieces_{0}, refinedPieces_{0};
};

class Chip {
public:
    using Work = std::function<void(id<MTLComputeCommandEncoder>)>;
    using PieceKind = SimulatedFailures::PieceKind;
    struct Piece {
        id<MTLCommandBuffer> commands;
        bool simulatesFailure;
    };
    struct PadOnChip {
        id<MTLBuffer> tiles, places;
        std::vector<std::shared_ptr<const drawing::Tile>> shown;
        int worldsSinceUsed = 0;
    };
    struct ThingsOnChip {
        id<MTLAccelerationStructure> structure;
        id<MTLBuffer> placements, meshes;
        id<MTLCommandBuffer> buildCommands;
        std::vector<std::shared_ptr<const PadOnChip>> pads;
    };

    static Chip& instance();

    id<MTLDevice> device() const { return device_; }
    id<MTLCommandQueue> queue() const { return queue_; }
    id<MTLBuffer> coatReflectance() const { return coatReflectance_; }
    const std::string& whyUnavailable(bool forBentView = false) const { return forBentView && whyUnavailable_.empty() ? whyBentIsUnavailable_ : whyUnavailable_; }

    id<MTLBuffer> newBuffer(size_t bytes, MTLResourceOptions options = MTLResourceStorageModeShared);
    id<MTLTexture> newPrivateTexture(MTLPixelFormat format, int width, int height);
    id<MTLComputePipelineState> program(NSString* name, bool forBentView = false);
    id<MTLComputePipelineState> program(NSString* name, bool forBentView, std::string& whyNot);

    Piece start(const Work& work, PieceKind kind, bool stepsMayOverlap = false);
    bool finish(const Piece& piece, double& ms);
    bool runAll(const std::vector<Work>& works, PieceKind kind, double& ms);

    double samplesPerMs() const { return samplesPerMs_; }
    void learnSpeed(double samples, double ms);

    bool addNewShapes(const World& world);
    ThingsOnChip arrange(const World& world);
    void bindRoom(id<MTLComputeCommandEncoder> encoder, const Room& room);

private:
    struct ShapeOnChip {
        std::shared_ptr<const Shape> shape;
        id<MTLBuffer> corners, indices;
        id<MTLAccelerationStructure> triangles;
        int worldsSinceUsed = 0;
    };

    Chip();
    id<MTLLibrary> newLibrary(bool forBentView);
    bool buildStructures(const std::vector<ShapeOnChip*>& shapes);
    void keepInMemory(const std::vector<ShapeOnChip*>& shapes);
    void forgetShapesLongUnused(const World& world);
    const ShapeOnChip& shapeOnChip(const Shape& shape);
    std::shared_ptr<PadOnChip> padOnChip(const drawing::PadPicture& picture);
    void forgetPadsLongUnused();

    id<MTLDevice> device_;
    id<MTLCommandQueue> queue_;
    id<MTLLibrary> library_, bentLibrary_;
    std::once_flag bentLibraryIsMade_;
    id<MTLResidencySet> shapesInMemory_, photoInMemory_, padsInMemory_;
    id<MTLBuffer> coatReflectance_, photoTexels_;
    std::string whyUnavailable_, whyBentIsUnavailable_;
    std::atomic<double> samplesPerMs_{100000};
    std::mutex shapesMutex_, photoMutex_, padsMutex_;
    std::map<const Shape*, ShapeOnChip> shapes_;
    std::vector<std::shared_ptr<PadOnChip>> pads_;
    SimulatedFailures failures_;
};

}
