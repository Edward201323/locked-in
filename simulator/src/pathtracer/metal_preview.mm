#include "metal_preview.h"

#include <chrono>
#include <cmath>

#include "chip.h"

namespace pathtracer {

namespace {

const int kSamples = 2;     // fewer do not say how far apart they are
const int kMostBefore = 16;
const double kPiece = 4;    // milliseconds, about; the window's own drawing gets in between two of them
// A picture in a hurry is so much smaller than the view, each way. From one to the next nobody sees the difference.
const double kParts[] = {1, 0.9, 0.8, 0.71, 0.63, 0.56, 0.5, 0.44, 0.39, 0.35, 0.31, 0.27, 0.24, 0.21, 0.18, 0.15, 0.12, 0.1};
const int kPartCount = sizeof kParts / sizeof *kParts;
const double kAfresh = 100;  // milliseconds without a picture, after which the next may have another size at once
// How much brighter than its colour solid plastic has to be to stand in for plastic that light goes through, see quickExpose: the part of
// the way to white. Then pictures from close by are as bright as the finished ones.
const float kSolid = 0.4f;

// As in preview.metal.
struct Quick {
    uint32_t width, height;
    simd::uint2 sizeBefore;
    simd::uint2 within, withinBefore;
    uint32_t firstRow;
    uint32_t firstSample, samples;
    uint32_t seed;
    int32_t mostBounces;
    int32_t fromBefore;
    float mostBefore;
};
struct Glow {
    simd::uint2 cells;
    uint32_t cell;
};

// What a picture leaves for the next one.
struct Memory {
    id<MTLTexture> matte, rest, spots, guide, counts;
    simd::uint2 size{0, 0}, within{0, 0};
};
// The paper for all pictures of one view, whatever their size: a smaller one uses the upper left part of it.
struct Sheet {
    int width = 0, height = 0;    // coarse pixels, for the largest picture
    id<MTLTexture> fine, ground;  // twice as many each way
    id<MTLTexture> matte, rest, guide, spareMatte, spareRest, light;
    Memory memories[2];
    int newest = 0;
    id<MTLBuffer> nearGlow, farGlow, print;
};

double now() { return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now().time_since_epoch()).count(); }

}

struct MetalPreview::Insides {
    id<MTLComputePipelineState> look, expose, guide, rejoin, smooth, join, blurNear, blurFar, develop;
    std::shared_ptr<Sheet> sheet;   // of the last picture, which the next goes on from
    int width = 0, height = 0;      // of that picture
    std::shared_ptr<const World> worldBefore;
    View viewBefore;
    id<MTLBuffer> placementsBefore;
    uint32_t pictures = 0;
    double msForPixel = 6e-6;       // found out as it goes
    double doneAt = 0;
    int part = kPartCount - 1, calm = 0;  // of kParts, and for how many pictures there has been time for a larger one
    Times times;
    std::string failure;

    // How large the next picture in a hurry is. Within a movement it changes seldom and by one step, unless there is no time for that.
    double nextPart(double pixels, double budget) {
        const auto msFor = [&](int which) { return kParts[which] * kParts[which] * pixels * msForPixel; };
        if (now() - doneAt > kAfresh) {
            for (part = 0; part < kPartCount - 1 && msFor(part) > budget; ++part) {}
            calm = 0;
        } else if (msFor(part) > 1.12 * budget) {
            for (++part; part < kPartCount - 1 && msFor(part) > 1.4 * budget; ++part) {}
            part = std::min(part, kPartCount - 1), calm = 0;
        } else if (part > 0 && msFor(part - 1) < 0.88 * budget) {  // well below, or it would soon have to go back
            if (++calm >= 12) --part, calm = 0;
        } else {
            calm = 0;
        }
        return kParts[part];
    }

    std::shared_ptr<Sheet> sheetFor(const View& view) {
        const int width = (view.width + 1) / 2, height = (view.height + 1) / 2;
        if (sheet && sheet->width == width && sheet->height == height) return sheet;
        Chip& chip = Chip::instance();
        auto made = std::make_shared<Sheet>();
        made->width = width, made->height = height;
        bool room = true;
        auto texture = [&](MTLPixelFormat format, int times = 1) {
            MTLTextureDescriptor* plan = [MTLTextureDescriptor texture2DDescriptorWithPixelFormat:format width:width * times height:height * times mipmapped:NO];
            plan.usage = MTLTextureUsageShaderRead | MTLTextureUsageShaderWrite;
            plan.storageMode = MTLStorageModePrivate;
            const id<MTLTexture> one = [chip.device newTextureWithDescriptor:plan];
            room = room && one;
            return one;
        };
        for (__strong id<MTLTexture>* one : {&made->matte, &made->rest, &made->guide, &made->spareMatte, &made->spareRest, &made->light}) *one = texture(MTLPixelFormatRGBA16Float);
        made->fine = texture(MTLPixelFormatRG32Uint, 2), made->ground = texture(MTLPixelFormatRGBA16Float, 2);
        for (Memory& memory : made->memories) {
            memory.matte = texture(MTLPixelFormatRGBA16Float), memory.rest = texture(MTLPixelFormatRGBA16Float), memory.guide = texture(MTLPixelFormatRGBA16Float);
            memory.spots = texture(MTLPixelFormatRG32Uint), memory.counts = texture(MTLPixelFormatRG16Float);
        }
        made->nearGlow = chip.buffer((width / 2 + 1) * (height / 2 + 1) * sizeof(float4), MTLResourceStorageModePrivate);
        made->farGlow = chip.buffer((width / 8 + 1) * (height / 8 + 1) * sizeof(float4), MTLResourceStorageModePrivate);
        made->print = chip.buffer(static_cast<size_t>(width) * height * 4 * 4);
        return room && made->nearGlow && made->farGlow && made->print ? made : nullptr;
    }

    // One picture. False if it was stopped or the chip gave up, which `lost` says.
    bool attempt(const std::shared_ptr<const World>& world, const View& view, const Settings& settings, double part, bool hurry, const std::atomic<bool>* stop, bool& lost);
};

MetalPreview::MetalPreview() : insides_(new Insides) {
    @autoreleasepool {
        Insides& in = *insides_;
        Chip& chip = Chip::instance();
        in.look = chip.program(@"quickLook"), in.expose = chip.program(@"quickExpose"), in.guide = chip.program(@"quickGuide"), in.rejoin = chip.program(@"quickRejoin");
        in.smooth = chip.program(@"quickSmooth"), in.join = chip.program(@"quickJoin"), in.blurNear = chip.program(@"quickBlur"), in.blurFar = chip.program(@"quickBlurAgain"), in.develop = chip.program(@"quickDevelop");
    }
}
MetalPreview::~MetalPreview() = default;

const std::string& MetalPreview::failure() const { return insides_->failure; }
int MetalPreview::width() const { return insides_->width; }
int MetalPreview::height() const { return insides_->height; }
int MetalPreview::samples() const { return kSamples; }
const unsigned char* MetalPreview::forScreen() const { return static_cast<const unsigned char*>(insides_->sheet->print.contents); }
const MetalPreview::Times& MetalPreview::times() const { return insides_->times; }

bool MetalPreview::take(const std::shared_ptr<const World>& world, const View& view, const Settings& settings, double budget, bool hurry, const std::atomic<bool>* stop) {
    Insides& in = *insides_;
    @autoreleasepool {
        in.failure.clear();
        const double pixels = static_cast<double>(view.width) * view.height;
        const double part = hurry ? in.nextPart(pixels, budget) : std::min(1.0, std::sqrt(budget / (pixels * in.msForPixel)));
        // Nothing of a picture that failed is used, so it can simply be tried again, once.
        for (int attempt = 0; attempt < 2; ++attempt) {
            bool lost = false;
            if (in.attempt(world, view, settings, part, hurry, stop, lost)) return true;
            if (!lost) return false;
        }
        if (in.failure.empty()) in.failure = "the graphics chip gave up twice";
    }
    return false;
}

bool MetalPreview::Insides::attempt(const std::shared_ptr<const World>& world, const View& view, const Settings& settings, double part, bool hurry, const std::atomic<bool>* stop, bool& lost) {
    Chip& chip = Chip::instance();
    const double started = now();
    const std::shared_ptr<Sheet> old = sheet, paper = sheetFor(view);
    if (!chip.why.empty() || !paper) {
        failure = chip.why.empty() ? "the graphics chip has no room for the picture" : chip.why;
        lost = true;
        return false;
    }
    const uint32_t width = std::max(1, static_cast<int>(view.width * part / 2)), height = std::max(1, static_cast<int>(view.height * part / 2));
    Memory& memory = paper->memories[paper->newest ^ 1];
    const Memory before = old ? old->memories[old->newest] : memory;
    const bool goesOn = old && worldBefore && worldBefore->thingCount() == world->thingCount();
    // One after the other, so that over the pictures each fine pixel gets its turn.
    const simd::uint2 turns[] = {{0, 0}, {1, 1}, {1, 0}, {0, 1}};
    memory.within = turns[pictures % 4], memory.size = simd::make_uint2(width, height);
    const View from = goesOn ? viewBefore : view;
    const Chip::Things things = chip.arrange(*world);
    const id<MTLBuffer> solid = [chip.device newBufferWithBytes:things.placements.contents length:things.placements.length options:MTLResourceStorageModeShared];
    for (size_t i = 0; i < world->thingCount(); ++i) {
        Look& look = static_cast<Placement*>(solid.contents)[i].look;
        if (look.step > 0) look.color += (1.0f - look.color) * kSolid;
        look.step = 0;
    }
    Quick quick{width, height, before.size, memory.within, before.within, 0, pictures++ * kSamples, kSamples, settings.seed, settings.mostBounces, goesOn, static_cast<float>(kMostBefore)};

    const auto bind = [&](id<MTLComputeCommandEncoder> encoder) {
        [encoder setBytes:&quick length:sizeof quick atIndex:0];
        [encoder setBytes:&view length:sizeof view atIndex:2];
    };
    const auto bindScene = [&](id<MTLComputeCommandEncoder> encoder) {
        [encoder setBytes:&world->room length:sizeof(Room) atIndex:1];
        [encoder setBuffer:chip.gloss offset:0 atIndex:3];
        [encoder setAccelerationStructure:things.structure atBufferIndex:4];
        [encoder setBuffer:things.placements offset:0 atIndex:5];
        [encoder setBuffer:things.meshes offset:0 atIndex:6];
    };
    const auto each = [](id<MTLComputeCommandEncoder> encoder, id<MTLComputePipelineState> program, uint32_t across, uint32_t down) {
        [encoder setComputePipelineState:program];
        [encoder dispatchThreads:MTLSizeMake(across, down, 1) threadsPerThreadgroup:MTLSizeMake(8, 8, 1)];
    };

    std::vector<Chip::Work> works;
    works.push_back([&](id<MTLComputeCommandEncoder> encoder) {
        bind(encoder), bindScene(encoder);
        const id<MTLTexture> used[] = {paper->fine, paper->ground, memory.spots};
        [encoder setTextures:used withRange:NSMakeRange(0, 3)];
        each(encoder, look, 2 * width, 2 * height);
    });
    const uint32_t pieces = std::max(1.0, std::ceil(0.6 * 4 * width * height * msForPixel / kPiece)), rows = (height / pieces + 8) / 8 * 8;
    for (uint32_t row = 0; row < height; row += rows) {
        works.push_back([&, row](id<MTLComputeCommandEncoder> encoder) {
            quick.firstRow = row;
            bind(encoder), bindScene(encoder);
            [encoder setBuffer:solid offset:0 atIndex:9];
            const id<MTLTexture> used[] = {paper->matte, paper->rest};
            [encoder setTextures:used withRange:NSMakeRange(0, 2)];
            each(encoder, expose, width, std::min(rows, height - row));
        });
    }
    const size_t traced = works.size();
    works.push_back([&](id<MTLComputeCommandEncoder> encoder) {
        bind(encoder);
        [encoder setBuffer:things.placements offset:0 atIndex:5];
        [encoder setBytes:&from length:sizeof from atIndex:7];
        [encoder setBuffer:goesOn ? placementsBefore : things.placements offset:0 atIndex:8];
        const id<MTLTexture> used[] = {paper->matte, paper->rest};
        [encoder setTextures:used withRange:NSMakeRange(0, 2)];
        [encoder setTexture:memory.spots atIndex:3];
        for (int step : {1, 2}) {
            [encoder setBytes:&step length:sizeof step atIndex:1];
            [encoder setTexture:step == 1 ? paper->guide : paper->light atIndex:5];
            [encoder setTexture:step == 1 ? paper->light : paper->guide atIndex:6];
            each(encoder, guide, width, height);
        }
        const id<MTLTexture> more[] = {paper->guide, memory.guide, memory.matte, memory.rest, memory.counts, before.matte, before.rest, before.spots, before.guide, before.counts};
        [encoder setTextures:more withRange:NSMakeRange(5, 10)];
        each(encoder, rejoin, width, height);
    });
    const int steps[] = {16, 8, 4, 2, 1};
    id<MTLTexture> matte = memory.matte, rest = memory.rest;  // as far as they have got
    const id<MTLTexture> matteOf[] = {paper->matte, paper->spareMatte}, restOf[] = {paper->rest, paper->spareRest};
    for (int i = 0; i < 5; ++i) {
        const id<MTLTexture> matteTo = matteOf[i % 2], restTo = restOf[i % 2];
        works.push_back([&, i, matte, rest, matteTo, restTo](id<MTLComputeCommandEncoder> encoder) {
            bind(encoder);
            [encoder setBytes:&steps[i] length:sizeof(int) atIndex:1];
            const id<MTLTexture> used[] = {matte, rest};
            [encoder setTextures:used withRange:NSMakeRange(0, 2)];
            [encoder setTexture:memory.spots atIndex:3];
            [encoder setTexture:memory.guide atIndex:5];
            [encoder setTexture:matteTo atIndex:7];
            [encoder setTexture:restTo atIndex:8];
            each(encoder, smooth, width, height);
        });
        matte = matteTo, rest = restTo;
    }
    works.push_back([&](id<MTLComputeCommandEncoder> encoder) {
        bind(encoder);
        const id<MTLTexture> used[] = {matte, rest, paper->ground, memory.spots, paper->fine};
        [encoder setTextures:used withRange:NSMakeRange(0, 5)];
        [encoder setTexture:paper->light atIndex:7];
        each(encoder, join, width, height);
        // As wide as in the finished picture, see MetalExposure::print().
        const uint32_t cell = std::max(2, static_cast<int>(std::lround((static_cast<long>(view.width) * view.height <= 1500000 ? 16 : 32) * part / 2)));
        const auto glowOf = [&](uint32_t size) { return Glow{simd::make_uint2((width + size - 1) / size, (height + size - 1) / size), size}; };
        const Glow near = glowOf(cell), far = glowOf(cell * 4);
        [encoder setBytes:&near length:sizeof near atIndex:1];
        [encoder setBuffer:paper->nearGlow offset:0 atIndex:3];
        [encoder setBytes:&far length:sizeof far atIndex:4];
        [encoder setBuffer:paper->farGlow offset:0 atIndex:5];
        [encoder setBuffer:paper->print offset:0 atIndex:6];
        each(encoder, blurNear, near.cells.x, near.cells.y);
        each(encoder, blurFar, far.cells.x, far.cells.y);
        each(encoder, develop, 2 * width, 2 * height);
    });

    std::vector<Chip::Piece> handed;
    double ms = 0;
    bool good = true;
    size_t finished = 0;
    // In a hurry the chip gets all pieces at once. Else never more than two, so that it can be stopped.
    for (const Chip::Work& work : works) {
        if (!hurry && handed.size() >= finished + 2) good = chip.finish(handed[finished++], ms) && good;
        if (!good || (!hurry && stop && *stop)) break;
        handed.push_back(chip.begin(work));
    }
    while (finished < handed.size()) good = chip.finish(handed[finished++], ms) && good;
    lost = !good || things.made.status != MTLCommandBufferStatusCompleted;
    if (lost || handed.size() < works.size()) return false;

    times = {};
    times.all = now() - started, times.chip = (handed.back().buffer.GPUEndTime - things.made.GPUStartTime) * 1000;
    for (size_t i = 0; i < handed.size(); ++i) (i < traced ? times.trace : times.filter) += msOf(handed[i].buffer);
    paper->newest ^= 1;
    sheet = paper, this->width = 2 * width, this->height = 2 * height;
    worldBefore = world, viewBefore = view, placementsBefore = things.placements;
    // The first picture after a pause also waits for the chip to wake up.
    const double cost = times.all / (4.0 * width * height);
    if (hurry && started - doneAt < kAfresh) msForPixel += 0.3 * (std::min(cost, 2 * msForPixel) - msForPixel);
    doneAt = now();
    return true;
}

}
