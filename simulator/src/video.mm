#include "video.h"

#import <AVFoundation/AVFoundation.h>
#import <CoreMedia/CoreMedia.h>
#import <CoreVideo/CoreVideo.h>

#include <cstring>

struct VideoWriter::State {
    AVAssetWriter* writer = nil;
    AVAssetWriterInput* input = nil;
    AVAssetWriterInputPixelBufferAdaptor* adaptor = nil;
};

namespace {

const int kTicksPerSecond = 600;

int evenAtMost(int size) {
    return size - size % 2;
}

std::string describe(NSError* problem, const char* fallback) {
    return problem ? problem.localizedDescription.UTF8String : fallback;
}

}

VideoWriter::~VideoWriter() {
    std::string ignored;
    finish(ignored);
}

bool VideoWriter::start(const std::string& path, int width, int height, std::string& error) {
    std::string ignored;
    finish(ignored);
    @autoreleasepool {
        sourceWidth_ = width;
        sourceHeight_ = height;
        width_ = evenAtMost(width);
        height_ = evenAtMost(height);
        if (width_ < 2 || height_ < 2) {
            error = "the window is too small to film";
            return false;
        }
        NSURL* file = [NSURL fileURLWithPath:[NSString stringWithUTF8String:path.c_str()]];
        [[NSFileManager defaultManager] removeItemAtURL:file error:nil];
        NSError* problem = nil;
        AVAssetWriter* writer = [[AVAssetWriter alloc] initWithURL:file fileType:AVFileTypeMPEG4 error:&problem];
        if (!writer) {
            error = "cannot make " + path + ": " + describe(problem, "unknown reason");
            return false;
        }
        NSDictionary* compression = @{
            AVVideoAverageBitRateKey : @(static_cast<long long>(width_) * height_ * 4),
            AVVideoExpectedSourceFrameRateKey : @60,
            AVVideoMaxKeyFrameIntervalKey : @120,
        };
        NSDictionary* settings = @{
            AVVideoCodecKey : AVVideoCodecTypeH264,
            AVVideoWidthKey : @(width_),
            AVVideoHeightKey : @(height_),
            AVVideoCompressionPropertiesKey : compression,
        };
        AVAssetWriterInput* input = [AVAssetWriterInput assetWriterInputWithMediaType:AVMediaTypeVideo
                                                                       outputSettings:settings];
        input.expectsMediaDataInRealTime = YES;
        NSDictionary* pictures = @{
            (id)kCVPixelBufferPixelFormatTypeKey : @(kCVPixelFormatType_32BGRA),
            (id)kCVPixelBufferWidthKey : @(width_),
            (id)kCVPixelBufferHeightKey : @(height_),
        };
        AVAssetWriterInputPixelBufferAdaptor* adaptor = [AVAssetWriterInputPixelBufferAdaptor
            assetWriterInputPixelBufferAdaptorWithAssetWriterInput:input
                                       sourcePixelBufferAttributes:pictures];
        if (![writer canAddInput:input]) {
            error = "the encoder will not take pictures of this size";
            return false;
        }
        [writer addInput:input];
        if (![writer startWriting]) {
            error = "cannot write " + path + ": " + describe(writer.error, "unknown reason");
            return false;
        }
        [writer startSessionAtSourceTime:kCMTimeZero];
        state_ = new State{writer, input, adaptor};
        frames_ = 0;
        lastSeconds_ = -1;
    }
    return true;
}

bool VideoWriter::add(const unsigned char* bottomUpBgra, double seconds) {
    if (!state_) return false;
    @autoreleasepool {
        if (!state_->input.readyForMoreMediaData || !state_->adaptor.pixelBufferPool) return false;
        if (seconds <= lastSeconds_) seconds = lastSeconds_ + 1.0 / kTicksPerSecond;
        CVPixelBufferRef picture = nullptr;
        const CVReturn created =
            CVPixelBufferPoolCreatePixelBuffer(nullptr, state_->adaptor.pixelBufferPool, &picture);
        if (created != kCVReturnSuccess || !picture) return false;

        CVPixelBufferLockBaseAddress(picture, 0);
        unsigned char* topRow = static_cast<unsigned char*>(CVPixelBufferGetBaseAddress(picture));
        const size_t bytesPerRow = CVPixelBufferGetBytesPerRow(picture);
        const size_t sourceBytesPerRow = static_cast<size_t>(sourceWidth_) * 4;
        for (int y = 0; y < height_; ++y) {
            const unsigned char* sourceRow = bottomUpBgra + (sourceHeight_ - 1 - y) * sourceBytesPerRow;
            std::memcpy(topRow + y * bytesPerRow, sourceRow, static_cast<size_t>(width_) * 4);
        }
        CVPixelBufferUnlockBaseAddress(picture, 0);

        const CMTime time = CMTimeMakeWithSeconds(seconds, kTicksPerSecond);
        const bool taken = [state_->adaptor appendPixelBuffer:picture withPresentationTime:time];
        CVPixelBufferRelease(picture);
        if (!taken) return false;
        lastSeconds_ = seconds;
        ++frames_;
    }
    return true;
}

bool VideoWriter::finish(std::string& error) {
    if (!state_) return true;
    bool complete = false;
    @autoreleasepool {
        AVAssetWriter* writer = state_->writer;
        [state_->input markAsFinished];
        dispatch_semaphore_t done = dispatch_semaphore_create(0);
        [writer finishWritingWithCompletionHandler:^{
          dispatch_semaphore_signal(done);
        }];
        dispatch_semaphore_wait(done, dispatch_time(DISPATCH_TIME_NOW, 15 * NSEC_PER_SEC));
        complete = writer.status == AVAssetWriterStatusCompleted;
        if (!complete) error = describe(writer.error, "the film could not be finished");
    }
    delete state_;
    state_ = nullptr;
    return complete;
}
