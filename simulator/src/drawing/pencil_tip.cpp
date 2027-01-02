#include "drawing/pencil_tip.h"

#include <algorithm>
#include <cmath>

#include "drawing/scatter.h"

namespace drawing {

TipContact PencilTip::contactUnder(double newtons) const {
    const double wanted = newtons / guessed::kPadStiffnessNewtonsPerMm4, flat = flatMm_;
    double beyond = std::min(std::sqrt(std::sqrt(2 * wanted)), std::sqrt(wanted) / flat);
    for (int round = 0; round < 8; ++round) {
        const double carried = beyond * beyond * (flat * flat + beyond * (4.0 / 3 * flat + beyond / 2));
        const double slope = beyond * (2 * flat * flat + beyond * (4 * flat + 2 * beyond));
        beyond -= (carried - wanted) / slope;
    }
    return {flat, beyond};
}

PencilTip::Face PencilTip::unworn(uint32_t face) {
    Face bumps;
    for (uint32_t bump = 0; bump < bumps.size(); ++bump) {
        bumps[bump] = static_cast<float>(1 + guessed::kFaceUnevenness * (2 * scatteredShare(bump % kFaceBumps, bump / kFaceBumps, face) - 1));
    }
    return bumps;
}

void PencilTip::shapeFace() {
    const float age = static_cast<float>(slidMm_ / guessed::kFaceLastsMm);
    const uint32_t worn = static_cast<uint32_t>(age);
    if (worn != worn_) before_ = unworn(worn), after_ = unworn(worn + 1), worn_ = worn;
    const float next = eased(age - worn);
    for (size_t bump = 0; bump < face_.size(); ++bump) face_[bump] = before_[bump] * (1 - next) + after_[bump] * next;
}

void PencilTip::slide(double newtons, double mm) {
    flatMm_ += measured::kWornMm3PerNewtonMm * newtons * mm * guessed::kConeRadiusPerHeight / (kPi * flatMm_ * flatMm_);
    slidMm_ += mm;
    if (slidMm_ < faceShapedAtMm_ + kFaceShapedEveryMm) return;
    faceShapedAtMm_ = slidMm_;
    shapeFace();
}

}
