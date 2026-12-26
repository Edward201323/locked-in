#pragma once

#include <memory>

#import <MetalFX/MetalFX.h>

namespace pathtracer {

// Makes the scaler that turns a row of small pictures into a large sharp one. That can take seconds, so it happens in
// the background.
class MotionScaler {
public:
    static bool canEnlarge(int fromWidth, int fromHeight, int toWidth, int toHeight);

    void startMaking(int width, int height);
    id<MTLFXTemporalScaler> madeFor(int width, int height) const;

private:
    struct Making;
    std::shared_ptr<Making> making_;
};

}
