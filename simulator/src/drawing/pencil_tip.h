#pragma once

#include <array>
#include <cmath>

#include "drawing/pencil_numbers.h"
#include "drawing/scatter.h"

namespace drawing {

constexpr double kPi = 3.14159265358979323846;

struct TipContact {
    double flatMm = 0, beyondFlatMm = 0;

    double radiusMm() const { return flatMm + beyondFlatMm; }
    float megapascalsAt(float acrossMm, float downMm) const {
        constexpr float longer = static_cast<float>(guessed::kTipLongerThanWide);
        const float along = acrossMm + downMm, beside = acrossMm - downMm;
        const float squaredMm = (along * along / longer + beside * beside * longer) / 2;
        const float flat = static_cast<float>(flatMm), beyond = static_cast<float>(beyondFlatMm);
        const float past = squaredMm <= flat * flat ? 0 : std::sqrt(squaredMm) - flat;
        const float sunkIn = beyond * beyond - past * past;
        return sunkIn > 0 ? static_cast<float>(guessed::kPadStiffnessNewtonsPerMm4 / kPi) * sunkIn : 0;
    }
};

class PencilTip {
public:
    PencilTip() { shapeFace(); }

    TipContact contactUnder(double newtons) const;
    double betweenMarksMm() const { return kBetweenMarksInFlatRadius * flatMm_; }
    float evennessAt(float xMm, float yMm) const {
        const float u = xMm * static_cast<float>(1 / guessed::kFaceBumpMm) + 1024, v = yMm * static_cast<float>(1 / guessed::kFaceBumpMm) + 1024;
        const int left = static_cast<int>(u), top = static_cast<int>(v);
        const float x = eased(u - left), y = eased(v - top);
        const auto at = [&](int across, int down) { return face_[(down % kFaceBumps) * kFaceBumps + across % kFaceBumps]; };
        return (at(left, top) * (1 - x) + at(left + 1, top) * x) * (1 - y) + (at(left, top + 1) * (1 - x) + at(left + 1, top + 1) * x) * y;
    }
    void slide(double newtons, double mm);

private:
    static constexpr int kFaceBumps = 32;
    static constexpr double kBetweenMarksInFlatRadius = 0.4;
    static constexpr double kFaceShapedEveryMm = 0.25;

    void shapeFace();

    using Face = std::array<float, kFaceBumps * kFaceBumps>;
    static Face unworn(uint32_t face);

    Face face_, before_ = unworn(0), after_ = unworn(1);
    uint32_t worn_ = 0;
    double faceShapedAtMm_ = 0;
    double flatMm_ = guessed::kSharpFlatRadiusMm;
    double slidMm_ = 0;
};

}
