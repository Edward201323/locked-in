#pragma once

#include <memory>

#import <MetalFX/MetalFX.h>

namespace pathtracer {

class MotionScaler {
public:
    static bool canEnlarge(int fromWidth, int fromHeight, int toWidth, int toHeight);

    void startMakingInBackground(int width, int height);
    id<MTLFXTemporalScaler> madeFor(int width, int height) const;

private:
    struct Making;
    std::shared_ptr<Making> making_;
};

}
