#include "control_form.h"

#include <algorithm>
#include <cmath>

namespace physics {

namespace {

const double kDegree = M_PI / 180;
const double kBaseHeight = 0.02, kBaseAround = 0.01;

const double kCapTravelPerSize = 0.0043 / 0.022;
const double kCapIsOnAt = 2.6 / 4.3;
const double kCapStandsOutWhenPressed = 0.003;

const double kLeverSwing = 13 * kDegree;
const double kLeverBelowTop = 0.25;
const double kLeverWidth = 0.3, kThinnestLever = 0.005;

const double kKnobTurns = 300 * kDegree, kKnobIsOnAt = 3 * kDegree;
const double kKnobHeight = 0.75;

const Quat kZToY = turnAlong({-M_PI / 2, 0, 0}), kUpsideDown = turnAlong({M_PI, 0, 0});

}

ControlRange sizesOf(ControlKind kind) {
    switch (kind) {
        case ControlKind::Button:
            return {0.010, 0.022, 0.044};
        case ControlKind::Switch:
            return {0.010, 0.0175, 0.035};
        case ControlKind::Knob:
            return {0.012, 0.019, 0.038};
    }
}

ControlRange resistancesOf(ControlKind kind) {
    switch (kind) {
        case ControlKind::Button:
            return {1, 3.8, 6};
        case ControlKind::Switch:
            return {0.5, 1.84, 4};
        case ControlKind::Knob:
            return {0.002, 0.01, 0.02};
    }
}

ControlForm formOf(ControlKind kind, double size) {
    ControlForm form;
    form.kind = kind;
    const double wide = size + 2 * kBaseAround, top = kBaseHeight / 2;
    form.base = {{wide, wide, kBaseHeight}, {}};
    switch (kind) {
        case ControlKind::Button: {
            const double travel = kCapTravelPerSize * size, height = travel + kCapStandsOutWhenPressed;
            form.moving = {{size, size, height}, {{0, 0, top + height / 2}, {}}};
            form.touch = {{0, 0, top + height}, {}};
            form.hinge = {{0, 0, top}, kUpsideDown};
            form.slides = true;
            form.highest = travel;
            form.turnsOnAbove = kCapIsOnAt * travel;
            break;
        }
        case ControlKind::Switch: {
            const double width = std::max(kThinnestLever, kLeverWidth * size);
            form.lever = (1 + kLeverBelowTop) * size;
            form.moving = {{width, width, form.lever}, {{0, 0, top + size - form.lever / 2}, {}}};
            form.touch = {{0, 0, top + size}, {}};
            form.hinge = {{0, 0, top + size - form.lever}, kZToY};
            form.lowest = -kLeverSwing;
            form.highest = kLeverSwing;
            break;
        }
        case ControlKind::Knob: {
            const double height = kKnobHeight * size;
            form.moving = {{size, size, height}, {{0, 0, top + height / 2}, {}}};
            form.touch = {{0, 0, top + height}, {}};
            form.hinge = {{0, 0, top}, kUpsideDown};
            form.highest = kKnobTurns;
            form.turnsOnAbove = kKnobIsOnAt;
            break;
        }
    }
    return form;
}

Pose movingAt(const ControlForm& form, double angle) {
    const Pose way = form.slides ? Pose{{0, 0, angle}, {}} : Pose{{}, turnAlong({0, 0, angle})};
    return form.hinge * way * inverseOf(form.hinge);
}

bool isOn(const ControlForm& form, double angle) { return angle > form.turnsOnAbove; }

double shareOf(const ControlForm& form, double angle) {
    return std::clamp((angle - form.lowest) / (form.highest - form.lowest), 0.0, 1.0);
}

double angleAt(const ControlForm& form, double share) {
    return form.lowest + std::clamp(share, 0.0, 1.0) * (form.highest - form.lowest);
}

}
