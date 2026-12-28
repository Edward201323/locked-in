#include "tipping_news.h"

#include <algorithm>
#include <vector>

void TippingNews::follow(const ScenePhysics& physics, const SceneLayout& layout, double now, Toast& toast) {
    const std::vector<int>& tipped = physics.tippedOver();
    told_ = std::min(told_, tipped.size());  // None after a reset.
    const bool somethingElseIsSaid = now < toast.until;
    if (told_ == tipped.size() || somethingElseIsSaid) return;
    const Part* const robot = layout.find(tipped[told_++]);
    toast = {robot->name + " tipped over. Anchor it to hold it down.", now + kToastSeconds};
}
