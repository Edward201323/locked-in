#include "tree.h"

#include <algorithm>
#include <cmath>
#include <numeric>

namespace pathtracer {

namespace {

const int kBins = 16;

struct ItemRange {
    uint32_t first, count;
};

struct Split {
    int axis = -1;
    int firstRightBin = 0;
    float cost = kPracticallyInfinite;

    bool found() const { return axis >= 0; }
};

int binOf(float centre, float low, float size) {
    return std::min(static_cast<int>((centre - low) / size * kBins), kBins - 1);
}

class HierarchyBuilder {
public:
    HierarchyBuilder(const std::vector<Box>& items, uint32_t maxItemsInLeaf)
        : items_(items), maxItemsInLeaf_(maxItemsInLeaf) {
        centres_.reserve(items.size());
        for (const Box& box : items) centres_.push_back((box.low + box.high) * 0.5f);
        tree_.itemOrder.resize(items.size());
        std::iota(tree_.itemOrder.begin(), tree_.itemOrder.end(), 0);
        tree_.nodes.reserve(items.size() * 2);
    }

    BoundingVolumeHierarchy build() {
        tree_.nodes.resize(1);
        buildNode(0, {0, static_cast<uint32_t>(items_.size())}, 0);
        return std::move(tree_);
    }

private:
    void setBox(BoundingVolumeHierarchy::Node& node, const Box& box) const {
        for (int axis = 0; axis < 3; ++axis) {
            const float roundingSlack = 2e-7f * std::max(std::fabs(box.low[axis]), std::fabs(box.high[axis]));
            node.low[axis] = box.low[axis] - roundingSlack;
            node.high[axis] = box.high[axis] + roundingSlack;
        }
    }

    Split cheapestSplitAlong(int axis, ItemRange range, const Box& centreBounds) const {
        const float low = centreBounds.low[axis];
        const float size = centreBounds.high[axis] - low;
        Split best;
        if (!(size > 0)) return best;

        Box boxes[kBins];
        uint32_t counts[kBins] = {};
        for (uint32_t i = range.first; i < range.first + range.count; ++i) {
            const uint32_t item = tree_.itemOrder[i];
            const int bin = binOf(centres_[item][axis], low, size);
            boxes[bin].add(items_[item]);
            ++counts[bin];
        }

        float rightCosts[kBins] = {};
        Box right;
        uint32_t rightCount = 0;
        for (int bin = kBins - 1; bin > 0; --bin) {
            right.add(boxes[bin]);
            rightCount += counts[bin];
            rightCosts[bin] = rightCount > 0 ? right.halfArea() * rightCount : 0;
        }

        Box left;
        uint32_t leftCount = 0;
        for (int bin = 1; bin < kBins; ++bin) {
            left.add(boxes[bin - 1]);
            leftCount += counts[bin - 1];
            if (leftCount == 0 || leftCount == range.count) continue;
            const float cost = left.halfArea() * leftCount + rightCosts[bin];
            if (cost < best.cost) best = {axis, bin, cost};
        }
        return best;
    }

    Split cheapestSplit(ItemRange range, const Box& centreBounds) const {
        Split best;
        for (int axis = 0; axis < 3; ++axis) {
            const Split split = cheapestSplitAlong(axis, range, centreBounds);
            if (split.cost < best.cost) best = split;
        }
        return best;
    }

    uint32_t partition(ItemRange range, const Box& centreBounds, const Split& split) {
        if (!split.found()) return range.first + range.count / 2;
        const float low = centreBounds.low[split.axis];
        const float size = centreBounds.high[split.axis] - low;
        const auto first = tree_.itemOrder.begin() + range.first;
        const auto middle = std::partition(first, first + range.count, [&](uint32_t item) {
            return binOf(centres_[item][split.axis], low, size) < split.firstRightBin;
        });
        return static_cast<uint32_t>(middle - tree_.itemOrder.begin());
    }

    void buildNode(uint32_t nodeIndex, ItemRange range, int depth) {
        Box bounds, centreBounds;
        for (uint32_t i = range.first; i < range.first + range.count; ++i) {
            const uint32_t item = tree_.itemOrder[i];
            bounds.add(items_[item]);
            centreBounds.add(centres_[item]);
        }
        setBox(tree_.nodes[nodeIndex], bounds);
        tree_.nodes[nodeIndex].firstItemOrChild = range.first;
        tree_.nodes[nodeIndex].itemCount = range.count;
        if (range.count <= 1 || depth >= kMaxTreeDepth) return;

        const Split split = cheapestSplit(range, centreBounds);
        const float ownArea = bounds.halfArea();
        const bool splittingPays = split.found() && split.cost + ownArea < ownArea * range.count;
        if (range.count <= maxItemsInLeaf_ && !splittingPays) return;

        const uint32_t middle = partition(range, centreBounds, split);
        const uint32_t left = static_cast<uint32_t>(tree_.nodes.size());
        const uint32_t right = left + 1;
        tree_.nodes.resize(left + 2);
        tree_.nodes[nodeIndex].firstItemOrChild = left;
        tree_.nodes[nodeIndex].itemCount = 0;
        buildNode(left, {range.first, middle - range.first}, depth + 1);
        buildNode(right, {middle, range.first + range.count - middle}, depth + 1);
    }

    const std::vector<Box>& items_;
    const uint32_t maxItemsInLeaf_;
    std::vector<float3> centres_;
    BoundingVolumeHierarchy tree_;
};

}

BoundingVolumeHierarchy buildHierarchy(const std::vector<Box>& items, uint32_t maxItemsInLeaf) {
    if (items.empty()) return {};
    return HierarchyBuilder(items, maxItemsInLeaf).build();
}

}
