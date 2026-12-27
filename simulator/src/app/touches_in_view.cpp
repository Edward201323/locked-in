#include "touches_in_view.h"

#include <algorithm>
#include <cmath>

namespace {

const Color kHolds = theme::hex(0x2F9BFF), kNearly = theme::hex(0xFFB21E), kSlides = theme::hex(0xFF2A2A);
const Color kBetween = theme::hex(0x3CCB6E);  // A mix of the first two would be as pale as the oak of the table.
const Color kDark{0.03f, 0.04f, 0.06f, 1};

Color mixed(Color a, Color b, float share) {
    return {a.r + (b.r - a.r) * share, a.g + (b.g - a.g) * share, a.b + (b.b - a.b) * share, a.a + (b.a - a.a) * share};
}

Color faded(Color color, double alpha) { return {color.r, color.g, color.b, static_cast<float>(color.a * alpha)}; }

}

Color colorOfTouch(Hold hold, double nearSliding) {
    if (hold == Hold::Slides) return kSlides;
    const double kStillWell = 0.3, kHalfWay = 0.55, kNearlySlides = 0.8;
    const auto share = [&](double from, double to) { return static_cast<float>(std::clamp((nearSliding - from) / (to - from), 0.0, 1.0)); };
    return nearSliding < kHalfWay ? mixed(kHolds, kBetween, share(kStillWell, kHalfWay)) : mixed(kBetween, kNearly, share(kHalfWay, kNearlySlides));
}

void drawTouches(Ui& ui, const std::vector<PartTouch>& touches, int pickedPart, const ViewCamera& camera, ViewSize view) {
    std::vector<const PartTouch*> order;
    for (const PartTouch& touch : touches) order.push_back(&touch);
    const auto isMeant = [&](const PartTouch& touch) { return pickedPart == 0 || touch.presser == pickedPart || touch.pressed == pickedPart; };
    std::stable_sort(order.begin(), order.end(), [&](const PartTouch* a, const PartTouch* b) {
        if (isMeant(*a) != isMeant(*b)) return isMeant(*b);
        if (a->isBehind != b->isBehind) return a->isBehind;
        return a->pressNewtons < b->pressNewtons;
    });
    for (const PartTouch* const each : order) {
        const PartTouch& touch = *each;
        const std::optional<ScreenPoint> at = camera.project(touch.at, view);
        if (!at) continue;
        const double newtons = length(touch.pushNewtons), size = std::cbrt(newtons);
        const double metres = 0.016 * std::sqrt(newtons), radius = 2 + 1.2 * size, width = 1.6 + 0.5 * size;
        const double alpha = (touch.isBehind ? 0.4 : 1) * (isMeant(touch) ? 1 : 0.25);
        const Color color = faded(colorOfTouch(touch.hold, touch.nearSliding), alpha), edge = faded(kDark, touch.isBehind ? 0 : 0.8 * alpha);
        // It stands in what presses, and ends where that presses.
        if (const std::optional<ScreenPoint> from = camera.project(touch.at - touch.pushNewtons * (metres / newtons), view)) {
            ui.line(from->x, from->y, at->x, at->y, width + 2, edge);
            ui.line(from->x, from->y, at->x, at->y, width, color);
        }
        ui.dot(at->x, at->y, radius + 1, edge);
        ui.dot(at->x, at->y, radius, color);
    }
}
