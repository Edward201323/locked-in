#include "tipping_news.h"

#include <algorithm>
#include <vector>

void TippingNews::follow(const ScenePhysics& physics, const SceneLayout& layout, double now, Toast& toast) {
    const std::vector<int>& tipped = physics.tippedOver();
    toldCount_ = std::min(toldCount_, tipped.size());
    const bool somethingElseIsSaid = now < toast.until;
    if (toldCount_ == tipped.size() || somethingElseIsSaid) return;
    const Part* const robot = layout.find(tipped[toldCount_++]);
    toast = {robot->name + " tipped over. Anchor it to hold it down.", now + kToastSeconds};
}
