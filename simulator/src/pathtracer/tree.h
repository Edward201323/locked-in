#pragma once

#include <cstdint>
#include <utility>
#include <vector>

#include "kernel.h"

namespace pathtracer {

struct Box {
    float3 low = vec3(kFar), high = vec3(-kFar);

    void add(float3 p) { low = simd::min(low, p), high = simd::max(high, p); }
    void add(const Box& other) { low = simd::min(low, other.low), high = simd::max(high, other.high); }
    float halfArea() const {
        const float3 size = simd::max(high - low, vec3(0));
        return size.x * size.y + size.y * size.z + size.z * size.x;
    }
};

// A bounding volume hierarchy: boxes in boxes, so that a ray looks only at the few things near its way.
struct Tree {
    struct alignas(32) Node {
        float low[3];
        uint32_t first;  // the first of its things in `order`, or the first of its two halves in `nodes`
        float high[3];
        uint32_t count;  // how many things; 0: it has two halves instead
    };
    std::vector<Node> nodes;
    std::vector<uint32_t> order;  // the numbers of the things that were put in
};

// Splits where the surface area heuristic says that rays will have the least to do, looking at 16 places along each axis.
Tree buildTree(const std::vector<Box>& things, uint32_t mostInLeaf);

// Shows `look(first, count)` every run of `order` that the ray could hit nearer than `nearest`, the near ones first. `look`
// makes `nearest` smaller when it finds something, and says true to end the search.
template <class Look>
inline bool walkTree(const Tree& tree, Ray ray, const float& nearest, Look look) {
    if (tree.nodes.empty()) return false;
    // A ray along a box's sides hardly moves towards the two it runs beside, but dividing by nothing would give no number.
    float3 slope;
    for (int axis = 0; axis < 3; ++axis) {
        const float along = ray.direction[axis];
        slope[axis] = 1.0f / (abs(along) > 1e-18f ? along : std::copysign(1e-18f, along));
    }
    auto enters = [&](const Tree::Node& node) {
        const float3 low{node.low[0], node.low[1], node.low[2]}, high{node.high[0], node.high[1], node.high[2]};
        const float3 a = (low - ray.origin) * slope, b = (high - ray.origin) * slope;
        const float3 in = simd_min(a, b), out = simd_max(a, b);
        const float enter = simd_reduce_max(in), leave = simd_reduce_min(out);
        // A little wider than exact, or rounding would lose rays that just touch a box.
        return enter <= leave * 1.0000004f && leave >= 0 && enter < nearest ? enter : kFar;
    };
    struct Waiting {
        uint32_t node;
        float enter;
    } stack[64];
    int depth = 0;
    if (enters(tree.nodes[0]) < kFar) stack[depth++] = {0, -kFar};
    while (depth) {
        const Waiting here = stack[--depth];
        if (here.enter >= nearest) continue;
        const Tree::Node& node = tree.nodes[here.node];
        if (node.count) {
            if (look(node.first, node.count)) return true;
            continue;
        }
        const float left = enters(tree.nodes[node.first]), right = enters(tree.nodes[node.first + 1]);
        const bool leftFirst = left <= right;
        const float nearer = leftFirst ? left : right, further = leftFirst ? right : left;
        if (further < kFar) stack[depth++] = {node.first + (leftFirst ? 1 : 0), further};
        if (nearer < kFar) stack[depth++] = {node.first + (leftFirst ? 0 : 1), nearer};
    }
    return false;
}

}
