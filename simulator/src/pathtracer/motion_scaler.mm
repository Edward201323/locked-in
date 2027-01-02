#include "motion_scaler.h"

#include <mutex>

#include "chip.h"
#include "enlarging_at_work.h"

namespace pathtracer {

namespace {

const int kMaxEnlargement = 3;
const int kMinPixelsAcross = 32;

id<MTLTexture> textureWithTypicalBrightness(id<MTLDevice> device) {
    const __fp16 kTypicalBrightness = 0.15f;
    MTLTextureDescriptor* descriptor = [MTLTextureDescriptor texture2DDescriptorWithPixelFormat:MTLPixelFormatR16Float
                                                                                          width:1
                                                                                         height:1
                                                                                      mipmapped:NO];
    const id<MTLTexture> texture = [device newTextureWithDescriptor:descriptor];
    [texture replaceRegion:MTLRegionMake2D(0, 0, 1, 1)
               mipmapLevel:0
                 withBytes:&kTypicalBrightness
               bytesPerRow:sizeof kTypicalBrightness];
    return texture;
}

id<MTLFXTemporalScaler> newScaler(id<MTLDevice> device, int width, int height) {
    if (width < kMinPixelsAcross || height < kMinPixelsAcross) return nil;
    MTLFXTemporalScalerDescriptor* descriptor = [MTLFXTemporalScalerDescriptor new];
    descriptor.colorTextureFormat = MTLPixelFormatRGBA16Float;
    descriptor.outputTextureFormat = MTLPixelFormatRGBA16Float;
    descriptor.depthTextureFormat = MTLPixelFormatR32Float;
    descriptor.motionTextureFormat = MTLPixelFormatRG16Float;
    descriptor.reactiveMaskTextureFormat = MTLPixelFormatR16Float;
    descriptor.reactiveMaskTextureEnabled = YES;
    descriptor.inputWidth = width / 2 * 2;
    descriptor.inputHeight = height / 2 * 2;
    descriptor.outputWidth = width;
    descriptor.outputHeight = height;
    descriptor.inputContentPropertiesEnabled = YES;
    descriptor.inputContentMinScale = 1;
    descriptor.inputContentMaxScale = kMaxEnlargement;
    descriptor.requiresSynchronousInitialization = YES;
    const id<MTLFXTemporalScaler> scaler = [descriptor newTemporalScalerWithDevice:device];
    scaler.exposureTexture = textureWithTypicalBrightness(device);
    scaler.depthReversed = YES;
    scaler.motionVectorScaleX = 1;
    scaler.motionVectorScaleY = 1;
    return scaler;
}

}

struct MotionScaler::Making {
    const int width, height;
    std::mutex mutex;
    id<MTLFXTemporalScaler> scaler;
};

bool MotionScaler::canEnlarge(int fromWidth, int fromHeight, int toWidth, int toHeight) {
    return toWidth <= kMaxEnlargement * fromWidth && toHeight <= kMaxEnlargement * fromHeight;
}

void MotionScaler::startMakingInBackground(int width, int height) {
    if (making_ && making_->width == width && making_->height == height) return;
    EnlargingAtWork::holdUpEndingSignals();
    const std::shared_ptr<Making> making(new Making{width, height, {}, nil});
    making_ = making;
    const id<MTLDevice> device = Chip::instance().device();
    dispatch_async(dispatch_get_global_queue(QOS_CLASS_USER_INITIATED, 0), ^{
        const id<MTLFXTemporalScaler> scaler = newScaler(device, width, height);
        const std::lock_guard<std::mutex> lock(making->mutex);
        making->scaler = scaler;
    });
}

id<MTLFXTemporalScaler> MotionScaler::madeFor(int width, int height) const {
    if (!making_ || making_->width != width || making_->height != height) return nil;
    const std::lock_guard<std::mutex> lock(making_->mutex);
    return making_->scaler;
}

}
