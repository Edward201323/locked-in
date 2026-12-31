#include "lens.h"

#include <cmath>
#include <optional>

#include "photo_room.h"

namespace pathtracer {

namespace {

const double kHalfHeightOfFullFrameMetres = 0.012;
const float kMayBeCoveredByMetres = 0.12f;
const float kNearestFocusMetres = 0.05f;
const float kFarthestFocusMetres = 100;

float distanceSeen(const World& world, Ray ray) {
    World::Hit hit;
    const float distance = world.nearest(ray, hit) ? hit.distance : kNoHitDistanceMetres;
    return world.room.hasPaper ? min(distance, distanceToBackground(world.room, ray)) : distance;
}

std::optional<float> depthSeenAt(const World& world, const View& view, float3 point) {
    const float3 way = point - view.eye;
    const float depth = dot(way, view.forward);
    if (depth < kNearestFocusMetres) return std::nullopt;
    const float across = dot(way, view.right) / (dot(view.right, view.right) * depth);
    const float upwards = dot(way, view.up) / (dot(view.up, view.up) * depth);
    if (abs(across) > 1 || abs(upwards) > 1) return std::nullopt;
    const float distance = length(way), seen = distanceSeen(world, {view.eye, normalize(way)});
    if (seen < distance - kMayBeCoveredByMetres) return std::nullopt;
    return depth * min(seen / distance, 1.0f);
}

float depthInMiddle(const World& world, const View& view) {
    const int kRaysToEachSide = 2;
    const float kShareOfPicture = 0.05f;
    float nearest = kNoHitDistanceMetres;
    for (int row = -kRaysToEachSide; row <= kRaysToEachSide; ++row) {
        for (int column = -kRaysToEachSide; column <= kRaysToEachSide; ++column) {
            const float each = kShareOfPicture / kRaysToEachSide;
            const float3 way = normalize(view.forward + view.right * (each * column) + view.up * (each * row));
            nearest = min(nearest, distanceSeen(world, {view.eye, way}) * dot(way, view.forward));
        }
    }
    return nearest;
}

}

double lensRadiusMetres(double verticalFovRadians, double fNumber) {
    const double focalLength = kHalfHeightOfFullFrameMetres / std::tan(verticalFovRadians / 2);
    return focalLength / (2 * fNumber);
}

double depthToFocusOn(const World& world, const View& view, const std::vector<Vec3>& wantedInFocus) {
    std::optional<float> depth;
    for (size_t i = 0; i < wantedInFocus.size() && !depth; ++i) depth = depthSeenAt(world, view, toFloat(wantedInFocus[i]));
    return clamp(depth ? *depth : depthInMiddle(world, view), kNearestFocusMetres, kFarthestFocusMetres);
}

}
