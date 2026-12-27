#include "openable_part.h"

#include <optional>

namespace {

std::optional<physics::OpenableKind> kindOf(PartShape shape) {
    switch (shape) {
        case PartShape::BoxWithLid:
            return physics::OpenableKind::BoxWithLid;
        case PartShape::CabinetWithDoor:
            return physics::OpenableKind::CabinetWithDoor;
        case PartShape::CabinetWithDrawer:
            return physics::OpenableKind::CabinetWithDrawer;
        default:
            return std::nullopt;
    }
}

}

bool isOpenable(const Part& part) {
    return kindOf(part.shape).has_value();
}

physics::OpenableForm formOf(const Part& part) {
    return physics::formOf(*kindOf(part.shape), part.sizeMetres, wallMetres(part), part.opening.hingeSide);
}

Vec3 smallestSizeOf(const Part& part) {
    return physics::smallestSizeOf(*kindOf(part.shape), wallMetres(part));
}

physics::Pose movingPoseOf(const Part& part) {
    const physics::OpenableForm form = formOf(part);
    return physics::openedBy(form, part.opening.share * form.highest);
}

std::vector<Vec3> cornersOf(const Part& part) {
    const physics::OpenableForm form = formOf(part);
    const physics::Pose at = physics::openedBy(form, part.opening.share * form.highest);
    const physics::Mat3 turn = mat3Of(at.turn);
    std::vector<Vec3> corners = cornersOfFrame(form);
    for (const Vec3& corner : cornersOfMoving(form)) corners.push_back(at.position + turn * corner);
    return corners;
}

double timesFriction(Moves moves) {
    switch (moves) {
        case Moves::Light:
            return 0.4;
        case Moves::Normal:
            return 1;
        case Moves::Stiff:
            return 4;
    }
}
