#pragma once

#include <cstdint>
#include <utility>
#include <vector>

#include "scene_types.h"

namespace pathtracer {

struct Box {
    float3 low = vec3(kPracticallyInfinite), high = vec3(-kPracticallyInfinite);

    void add(float3 p) {
        low = simd::min(low, p);
        high = simd::max(high, p);
    }
    void add(const Box& other) {
        low = simd::min(low, other.low);
        high = simd::max(high, other.high);
    }
    float halfArea() const {
        const float3 size = simd::max(high - low, vec3(0));
        return size.x * size.y + size.y * size.z + size.z * size.x;
    }
};

struct BoundingVolumeHierarchy {
    struct alignas(32) Node {
        float low[3];
        uint32_t firstItemOrChild;
        float high[3];
        uint32_t itemCount;

        bool isLeaf() const { return itemCount > 0; }
    };
    std::vector<Node> nodes;
    std::vector<uint32_t> itemOrder;
};

const int kMaxTreeDepth = 60;

BoundingVolumeHierarchy buildHierarchy(const std::vector<Box>& items, uint32_t maxItemsInLeaf);

inline float3 safeInverse(float3 direction) {
    const float kSmallestDivisor = 1e-18f;
    float3 inverse;
    for (int axis = 0; axis < 3; ++axis) {
        const float along = direction[axis];
        inverse[axis] = 1.0f / (abs(along) > kSmallestDivisor ? along : std::copysign(kSmallestDivisor, along));
    }
    return inverse;
}

inline float distanceToBox(const BoundingVolumeHierarchy::Node& node, float3 origin, float3 inverseDirection,
                           float maxDistance) {
    const float kRoundingSlack = 1.0000004f;
    const float3 low{node.low[0], node.low[1], node.low[2]};
    const float3 high{node.high[0], node.high[1], node.high[2]};
    const float3 toLow = (low - origin) * inverseDirection;
    const float3 toHigh = (high - origin) * inverseDirection;
    const float enter = simd_reduce_max(simd_min(toLow, toHigh));
    const float leave = simd_reduce_min(simd_max(toLow, toHigh));
    return enter <= leave * kRoundingSlack && leave >= 0 && enter < maxDistance ? enter : kNoHitDistanceMetres;
}

enum class AfterLeaf { Continue, Stop };

template <class VisitLeaf>
inline bool visitLeavesNearestFirst(const BoundingVolumeHierarchy& tree, Ray ray,
                                    const float& maxDistanceLoweredByVisits, VisitLeaf visitLeaf) {
    if (tree.nodes.empty()) return false;
    const float3 inverseDirection = safeInverse(ray.direction);
    const auto distanceTo = [&](uint32_t node) {
        return distanceToBox(tree.nodes[node], ray.origin, inverseDirection, maxDistanceLoweredByVisits);
    };
    struct PendingNode {
        uint32_t node;
        float distance;
    };
    PendingNode stack[kMaxTreeDepth + 4];
    int pending = 0;
    const auto push = [&](uint32_t node, float distance) {
        if (distance >= kNoHitDistanceMetres) return;
        stack[pending] = {node, distance};
        ++pending;
    };
    push(0, distanceTo(0));
    while (pending > 0) {
        --pending;
        const PendingNode current = stack[pending];
        if (current.distance >= maxDistanceLoweredByVisits) continue;
        const BoundingVolumeHierarchy::Node& node = tree.nodes[current.node];
        if (node.isLeaf()) {
            if (visitLeaf(node.firstItemOrChild, node.itemCount) == AfterLeaf::Stop) return true;
            continue;
        }
        const uint32_t left = node.firstItemOrChild;
        const uint32_t right = left + 1;
        const float leftDistance = distanceTo(left);
        const float rightDistance = distanceTo(right);
        if (leftDistance <= rightDistance) {
            push(right, rightDistance);
            push(left, leftDistance);
        } else {
            push(left, leftDistance);
            push(right, rightDistance);
        }
    }
    return false;
}

}
