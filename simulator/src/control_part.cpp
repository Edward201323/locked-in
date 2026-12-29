#include "control_part.h"

#include <algorithm>
#include <cmath>

std::optional<physics::ControlKind> controlKindOf(PartShape shape) {
    switch (shape) {
        case PartShape::Button:
            return physics::ControlKind::Button;
        case PartShape::Switch:
            return physics::ControlKind::Switch;
        case PartShape::Knob:
            return physics::ControlKind::Knob;
        default:
            return std::nullopt;
    }
}

bool isControl(const Part& part) {
    return controlKindOf(part.shape).has_value();
}

Vec3 baseOfControl(physics::ControlKind kind, double sizeMetres) {
    return physics::formOf(kind, sizeMetres).base.size;
}

double controlSizeOf(const Part& part) {
    const physics::ControlKind kind = *controlKindOf(part.shape);
    const double common = physics::sizesOf(kind).common;
    return part.sizeMetres.x - (baseOfControl(kind, common).x - common);
}

void giveControlSize(Part& part, double metres) {
    part.sizeMetres = baseOfControl(*controlKindOf(part.shape), metres);
}

physics::ControlForm controlFormOf(const Part& part) {
    return physics::formOf(*controlKindOf(part.shape), controlSizeOf(part));
}

double angleOf(const Part& part, double share) {
    return physics::angleAt(controlFormOf(part), share);
}

bool isOnAt(const Part& part, double share) {
    return physics::isOn(controlFormOf(part), angleOf(part, share));
}

double reachOfControl(const Part& part, Vec3 way) {
    const physics::ControlForm form = controlFormOf(part);
    const Vec3 half = form.base.size * 0.5, round = form.moving.size * 0.5;
    const physics::Pose at = physics::movingAt(form, physics::angleAt(form, part.opening.share)) * form.moving.at;
    const Vec3 wayOfMoving = intoAxesOf(mat3Of(at.turn), way);
    const double ofBase = std::fabs(way.x) * half.x + std::fabs(way.y) * half.y + std::fabs(way.z) * half.z;
    const double ofMoving = dot(at.position, way) + std::hypot(wayOfMoving.x * round.x, wayOfMoving.y * round.y) + std::fabs(wayOfMoving.z) * round.z;
    return std::max(ofBase, ofMoving);
}

double volumeOf(const physics::ControlForm& form) {
    const auto box = [](Vec3 size) { return size.x * size.y * size.z; };
    return box(form.base.size) + box(form.moving.size) * M_PI / 4;
}
