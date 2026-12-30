#include "control_mesh.h"

#include <algorithm>
#include <cmath>

#include "shapes.h"

namespace {

using physics::ControlForm;
using physics::ControlKind;

const double kDegree = M_PI / 180;
const double kEdgeRadius = 0.0008, kEdgeOfBase = 0.0005, kCornerOfBase = 0.0008;
const double kProud = 0.0003;
const double kRingWidth = 0.0035;
const double kDotAcross = 0.0032, kDotsFromKnob = 0.0048;
const double kPointerAtZero = 150 * kDegree;
const int kDotsOfKnob = 11;
const double kLitBeforeDot = 1.5 * kDegree;

Mesh disc(double across, double thick) {
    const double bevel = std::min(kProud / 2, thick / 4);
    return makeSlab({across, across, thick, across / 2, bevel, bevel});
}

double acrossLight(const ControlForm& form) {
    return form.kind == ControlKind::Knob ? kDotAcross : form.moving.size.x + 2 * kRingWidth;
}

}

Mesh makeControlBase(const ControlForm& form) {
    return makeRoundedSlab(form.base.size, kCornerOfBase, kEdgeOfBase);
}

Mesh makeControlMovingPiece(const ControlForm& form) {
    const Vec3 size = form.moving.size;
    return joined({{makeRoundedSlab(size, size.x / 2, kEdgeRadius), physics::matrixOf(form.moving.at)}});
}

Mesh makeControlPointer(const ControlForm& form) {
    const double radius = form.moving.size.x / 2, top = form.touch.position.z, wide = 0.12 * form.moving.size.x;
    const double inner = 0.25 * radius, outer = radius + kProud, thick = 2 * kProud, corner = kProud / 2;
    const Mat4 turned = rotationFromRpy(0, 0, kPointerAtZero);
    const Mesh above = makeSlab({outer - inner, wide, thick, corner, corner, 0});
    const double high = form.moving.size.z;
    const Mesh beside = makeSlab({thick, wide, high, corner, 0, 0});
    return joined({{above, turned * translation({(inner + outer) / 2, 0, top + kProud})},
                   {beside, turned * translation({outer - thick / 2, 0, top})}});
}

Mesh makeControlLight(const ControlForm& form) {
    return disc(acrossLight(form), 2 * kProud);
}

std::vector<ControlLight> lightsOf(const ControlForm& form) {
    const double top = form.base.size.z / 2 + kProud;
    if (form.kind != ControlKind::Knob) return {{{0, 0, top}, form.onAboveAngle}};
    std::vector<ControlLight> lights;
    const double away = form.moving.size.x / 2 + kDotsFromKnob;
    for (int i = 0; i < kDotsOfKnob; ++i) {
        const double angle = form.highest * i / (kDotsOfKnob - 1), at = kPointerAtZero - angle;
        lights.push_back({{away * std::cos(at), away * std::sin(at), top}, std::max(form.onAboveAngle, angle - kLitBeforeDot)});
    }
    return lights;
}
