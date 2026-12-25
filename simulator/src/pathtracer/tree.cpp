#include "tree.h"

#include <algorithm>
#include <cmath>
#include <numeric>

namespace pathtracer {

namespace {

const int kPlaces = 16;
const int kDeepest = 60;  // walkTree() has room for this

struct Builder {
    const std::vector<Box>& things;
    uint32_t mostInLeaf;
    Tree& tree;
    std::vector<float3> middles;

    // A hair wider than the box, for otherwise a ray that runs exactly in one of its faces is rounded to the outside.
    void fill(Tree::Node& node, const Box& box) const {
        for (int axis = 0; axis < 3; ++axis) {
            const float hair = 2e-7f * std::max(std::fabs(box.low[axis]), std::fabs(box.high[axis]));
            node.low[axis] = box.low[axis] - hair, node.high[axis] = box.high[axis] + hair;
        }
    }

    void split(uint32_t at, uint32_t first, uint32_t count, int depth) {
        Box all, centres;
        for (uint32_t i = first; i < first + count; ++i) all.add(things[tree.order[i]]), centres.add(middles[tree.order[i]]);
        fill(tree.nodes[at], all);
        tree.nodes[at].first = first, tree.nodes[at].count = count;
        if (count <= 1 || depth >= kDeepest) return;

        // Going through a box costs about as much as looking at one thing.
        float best = kFar;
        int bestAxis = -1, bestPlace = 0;
        const float3 size = centres.high - centres.low;
        for (int axis = 0; axis < 3; ++axis) {
            if (!(size[axis] > 0)) continue;
            Box boxes[kPlaces];
            uint32_t counts[kPlaces] = {};
            for (uint32_t i = first; i < first + count; ++i) {
                const int place = placeOf(middles[tree.order[i]][axis], centres.low[axis], size[axis]);
                boxes[place].add(things[tree.order[i]]);
                ++counts[place];
            }
            float after[kPlaces] = {};
            Box right;
            uint32_t rightCount = 0;
            for (int place = kPlaces - 1; place > 0; --place) {
                right.add(boxes[place]), rightCount += counts[place];
                after[place] = rightCount ? right.halfArea() * rightCount : 0;
            }
            Box left;
            uint32_t leftCount = 0;
            for (int place = 1; place < kPlaces; ++place) {
                left.add(boxes[place - 1]), leftCount += counts[place - 1];
                if (!leftCount || leftCount == count) continue;
                const float cost = left.halfArea() * leftCount + after[place];
                if (cost < best) best = cost, bestAxis = axis, bestPlace = place;
            }
        }
        const float whole = all.halfArea();
        if (count <= mostInLeaf && (bestAxis < 0 || best + whole >= whole * count)) return;
        uint32_t middle = first + count / 2;
        if (bestAxis >= 0) {
            const auto from = tree.order.begin() + first;
            middle = static_cast<uint32_t>(std::partition(from, from + count, [&](uint32_t thing) {
                return placeOf(middles[thing][bestAxis], centres.low[bestAxis], size[bestAxis]) < bestPlace;
            }) - tree.order.begin());
        }
        const uint32_t halves = static_cast<uint32_t>(tree.nodes.size());
        tree.nodes.resize(halves + 2);
        tree.nodes[at].first = halves, tree.nodes[at].count = 0;
        split(halves, first, middle - first, depth + 1);
        split(halves + 1, middle, first + count - middle, depth + 1);
    }

    static int placeOf(float middle, float low, float size) {
        return std::min(static_cast<int>((middle - low) / size * kPlaces), kPlaces - 1);
    }
};

}

Tree buildTree(const std::vector<Box>& things, uint32_t mostInLeaf) {
    Tree tree;
    if (things.empty()) return tree;
    tree.order.resize(things.size());
    std::iota(tree.order.begin(), tree.order.end(), 0);
    tree.nodes.reserve(things.size() * 2);
    tree.nodes.resize(1);
    Builder builder{things, mostInLeaf, tree, {}};
    builder.middles.reserve(things.size());
    for (const Box& box : things) builder.middles.push_back((box.low + box.high) * 0.5f);
    builder.split(0, 0, static_cast<uint32_t>(things.size()), 0);
    return tree;
}

}
