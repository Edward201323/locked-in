#pragma once

#include "random.h"
#include "scene_types.h"

namespace pathtracer {

inline float randomTentOffset(float random) {
    return random < 0.5f ? sqrt(2.0f * random) - 1.0f : 1.0f - sqrt(2.0f - 2.0f * random);
}

inline Ray cameraRay(METAL_CONSTANT const View& view, uint x, uint y, METAL_THREAD Random& random) {
    const float2 inPixel = nextRandomPair(random);
    const float dx = randomTentOffset(inPixel.x);
    const float dy = randomTentOffset(inPixel.y);
    const float acrossView = (float(x) + 0.5f + dx) / float(view.width) * 2.0f - 1.0f;
    const float upView = 1.0f - (float(y) + 0.5f + dy) / float(view.height) * 2.0f;
    Ray ray;
    ray.origin = view.eye;
    ray.direction = normalize(view.forward + view.right * acrossView + view.up * upView);
    return ray;
}

}
