#include "drawing/drawing.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <utility>

namespace drawing {

namespace {

constexpr double kMarksInTipRadius = 4;
constexpr double kGraphiteStepsPerLayer = 8000;
constexpr int kGreySteps = 4096;
constexpr double kFarthestMm = 1e6;

bool isOnPad(const Touch& at) { return at.xMm >= 0 && at.xMm <= kPadWidthMm && at.yMm >= 0 && at.yMm <= kPadHeightMm; }

float highestPressureOnGrain(float megapascals) {
    constexpr float stiffness = static_cast<float>(guessed::kGrainStiffnessMPa);
    return megapascals < stiffness / 2 ? std::sqrt(2 * stiffness * megapascals) : megapascals + stiffness / 2;
}

float pressureWithinCell(float inTheMiddle) {
    constexpr float spread = static_cast<float>(guessed::kGrainWithinCell * guessed::kGrainStiffnessMPa);
    if (inTheMiddle >= spread) return inTheMiddle;
    return inTheMiddle <= -spread ? 0 : (inTheMiddle + spread) * (inTheMiddle + spread) / (4 * spread);
}

std::array<float, 65536> reflectedThroughGraphite() {
    std::array<float, 65536> reflected;
    const double graphite = std::sqrt(guessed::kGraphiteReflectsOfPaper);
    for (size_t steps = 0; steps < reflected.size(); ++steps) {
        const double bare = std::exp(-static_cast<double>(steps) / kGraphiteStepsPerLayer);
        const double through = bare + (1 - bare) * graphite;
        reflected[steps] = static_cast<float>(through * through);
    }
    return reflected;
}

std::array<uint8_t, kGreySteps> greysOfReflected() {
    std::array<uint8_t, kGreySteps> greys;
    for (int step = 0; step < kGreySteps; ++step) {
        const double linear = (step + 0.5) / kGreySteps;
        const double shown = linear <= 0.0031308 ? 12.92 * linear : 1.055 * std::pow(linear, 1 / 2.4) - 0.055;
        greys[step] = static_cast<uint8_t>(std::lround(255 * shown));
    }
    return greys;
}

}

void CellArea::add(const CellArea& other) {
    if (other.isEmpty()) return;
    if (isEmpty()) {
        *this = other;
        return;
    }
    left = std::min(left, other.left), top = std::min(top, other.top);
    right = std::max(right, other.right), bottom = std::max(bottom, other.bottom);
}

Drawing::Drawing(std::shared_ptr<const Grain> grain)
    : grain_(std::move(grain)), graphite_(static_cast<size_t>(kPadColumns) * kPadRows, 0) {}

void Drawing::touch(int tool, Touch touch) {
    const bool isTouching = touch.newtons > 0 && std::isfinite(touch.newtons) && std::fabs(touch.xMm) < kFarthestMm && std::fabs(touch.yMm) < kFarthestMm;
    if (!isTouching) return lift(tool);
    Pencil& pencil = pencils_[tool];
    if (!pencil.onPad) {
        if (!isOnPad(touch)) return;
        pencil.onPad = OnPad{strokes_.size()};
        strokes_.push_back({tool, {touch}});
        markBetween(pencil, touch, touch);
        return;
    }
    std::vector<Touch>& touches = strokes_[pencil.onPad->stroke].touches;
    const Touch before = touches.back();
    if (touch == before) return;
    touches.push_back(touch);
    markBetween(pencil, before, touch);
    if (!isOnPad(touch)) lift(tool);
}

void Drawing::lift(int tool) {
    const auto found = pencils_.find(tool);
    if (found != pencils_.end()) found->second.onPad.reset();
}

void Drawing::clear() {
    strokes_.clear();
    pencils_.clear();
    std::fill(graphite_.begin(), graphite_.end(), static_cast<uint16_t>(0));
    changed_ = {0, 0, kPadColumns, kPadRows};
}

void Drawing::drawAgain(std::vector<Stroke> strokes) {
    clear();
    for (const Stroke& stroke : strokes) {
        for (const Touch& at : stroke.touches) touch(stroke.tool, at);
        lift(stroke.tool);
    }
}

void Drawing::markBetween(Pencil& pencil, const Touch& from, const Touch& to) {
    const double acrossMm = to.xMm - from.xMm, downMm = to.yMm - from.yMm;
    const double lengthMm = std::sqrt(acrossMm * acrossMm + downMm * downMm);
    const auto cellsOver = [&](double mm) { return lengthMm > 0 ? static_cast<int>(std::floor(guessed::kSmearedMm * mm / lengthMm * kCellsPerMm + 0.5)) : 0; };
    const Smear smear{cellsOver(acrossMm), cellsOver(downMm)};
    double& next = pencil.onPad->toNextMarkMm;
    while (next <= lengthMm) {
        const double share = lengthMm > 0 ? next / lengthMm : 0;
        const Touch at{from.xMm + share * acrossMm, from.yMm + share * downMm, from.newtons + share * (to.newtons - from.newtons)};
        if (!isOnPad(at)) return;
        const TipContact contact = pencil.tip.contactUnder(at.newtons);
        const double untilNextMm = std::max(kCellMm, contact.radiusMm() / kMarksInTipRadius);
        mark(pencil.tip, contact, at, smear, untilNextMm);
        pencil.tip.slide(at.newtons, untilNextMm);
        pencil.onPad->widestMm = contact.radiusMm();
        next += untilNextMm;
    }
    next -= lengthMm;
    if (!isOnPad(to)) return;
    const TipContact contact = pencil.tip.contactUnder(to.newtons);
    const double widerMm = contact.radiusMm() - pencil.onPad->widestMm;
    if (widerMm < kCellMm / 2) return;
    mark(pencil.tip, contact, to, smear, widerMm);
    pencil.onPad->widestMm = contact.radiusMm();
}

void Drawing::mark(const PencilTip& tip, const TipContact& contact, const Touch& at, const Smear& smear, double untilNextMm) {
    const double radius = contact.radiusMm() * std::sqrt(guessed::kTipLongerThanWide) * kCellsPerMm;
    const double middleColumn = at.xMm * kCellsPerMm - 0.5, middleRow = at.yMm * kCellsPerMm - 0.5;
    const CellArea under{std::max(0, static_cast<int>(std::ceil(middleColumn - radius))), std::max(0, static_cast<int>(std::ceil(middleRow - radius))),
                         std::min(kPadColumns, static_cast<int>(std::floor(middleColumn + radius)) + 1),
                         std::min(kPadRows, static_cast<int>(std::floor(middleRow + radius)) + 1)};
    if (under.isEmpty()) return;
    const int columns = under.right - under.left;
    pressed_.resize(static_cast<size_t>(columns) * (under.bottom - under.top));
    const float harderPerMm = static_cast<float>(guessed::kHarderOnOneSide / (std::sqrt(2 * guessed::kTipLongerThanWide) * contact.radiusMm()));
    float even = 0, uneven = 0;
    float* pressed = pressed_.data();
    for (int row = under.top; row < under.bottom; ++row) {
        const float down = static_cast<float>((row - middleRow) * kCellMm), firstAcross = static_cast<float>((under.left - middleColumn) * kCellMm);
        for (int column = 0; column < columns; ++column) {
            const float across = firstAcross + column * static_cast<float>(kCellMm);
            const float megapascals = contact.megapascalsAt(across, down);
            even += megapascals;
            uneven += *pressed++ = megapascals > 0 ? megapascals * tip.evennessAt(across, down) * (1 + harderPerMm * (across + down)) : 0;
        }
    }
    const float carryingAll = uneven > 0 ? even / uneven : 0;
    const float stepsPerMegapascal = static_cast<float>(kGraphiteStepsPerLayer * guessed::kDarkeningPerCoverage * measured::kCoveredPerTouchedArea /
                                                        measured::kHardnessMPa * untilNextMm / (2 * contact.radiusMm()));
    constexpr float stiffness = static_cast<float>(guessed::kGrainStiffnessMPa), perHeight = stiffness / Grain::kHighest;
    constexpr float onSpotShare = static_cast<float>(1 - guessed::kDustShare);
    constexpr float dustPerSquare = static_cast<float>(guessed::kDustShare / guessed::kDustLikeContactAtMPa);
    pressed = pressed_.data();
    for (int row = under.top; row < under.bottom; ++row) {
        const uint16_t* const heights = grain_->row(row);
        const uint16_t* const ahead = grain_->row(std::clamp(row + smear.rows, 0, kPadRows - 1));
        const uint16_t* const behind = grain_->row(std::clamp(row - smear.rows, 0, kPadRows - 1));
        uint16_t* const graphite = &graphite_[static_cast<size_t>(row) * kPadColumns];
        for (int column = under.left; column < under.right; ++column) {
            const float megapascals = *pressed++ * carryingAll;
            if (megapascals <= 0) continue;
            const int height = (heights[column] + ahead[std::clamp(column + smear.columns, 0, kPadColumns - 1)] +
                                behind[std::clamp(column - smear.columns, 0, kPadColumns - 1)]) / 3;
            const float onSpot = pressureWithinCell(highestPressureOnGrain(megapascals) - stiffness + perHeight * height);
            const float caught = grain_->holdOfSpot(row, column) * (onSpotShare * onSpot + dustPerSquare * megapascals * megapascals);
            graphite[column] = static_cast<uint16_t>(std::min(65535.0f, graphite[column] + std::floor(stepsPerMegapascal * caught + 0.5f)));
        }
    }
    changed_.add(under);
}

Picture Drawing::picture(int cellsPerPixel) const {
    cellsPerPixel = std::max(1, cellsPerPixel);
    Picture picture{cellsPerPixel, (kPadColumns - 1) / cellsPerPixel + 1, (kPadRows - 1) / cellsPerPixel + 1, {}};
    picture.grey.resize(static_cast<size_t>(picture.width) * picture.height);
    update(picture, {0, 0, kPadColumns, kPadRows});
    return picture;
}

CellArea Drawing::takeChanged() { return std::exchange(changed_, CellArea{}); }

void Drawing::update(Picture& picture, const CellArea& changed) const {
    static const std::array<float, 65536> reflected = reflectedThroughGraphite();
    static const std::array<uint8_t, kGreySteps> greys = greysOfReflected();
    if (changed.isEmpty()) return;
    const int cells = picture.cellsPerPixel;
    const float lowest = static_cast<float>(guessed::kPaperReflects * (1 - guessed::kGrainShading / 2));
    const float perHeight = static_cast<float>(guessed::kPaperReflects * guessed::kGrainShading) / Grain::kHighest;
    for (int y = changed.top / cells; y < std::min(picture.height, (changed.bottom - 1) / cells + 1); ++y) {
        for (int x = changed.left / cells; x < std::min(picture.width, (changed.right - 1) / cells + 1); ++x) {
            const int right = std::min(kPadColumns, (x + 1) * cells), bottom = std::min(kPadRows, (y + 1) * cells);
            float sum = 0;
            for (int row = y * cells; row < bottom; ++row) {
                const uint16_t* const heights = grain_->row(row);
                const uint16_t* const graphite = &graphite_[static_cast<size_t>(row) * kPadColumns];
                for (int column = x * cells; column < right; ++column) sum += reflected[graphite[column]] * (lowest + perHeight * heights[column]);
            }
            picture.grey[static_cast<size_t>(y) * picture.width + x] = greys[static_cast<int>(sum / ((right - x * cells) * (bottom - y * cells)) * kGreySteps)];
        }
    }
}

}
