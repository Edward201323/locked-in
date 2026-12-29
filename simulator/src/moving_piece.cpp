#include "moving_piece.h"

#include "control_part.h"
#include "openable_part.h"

bool hasMovingPiece(const Part& part) {
    return isOpenable(part) || isControl(part);
}

physics::Pose movingPoseOf(const Part& part) {
    if (isControl(part)) return physics::movingAt(controlFormOf(part), angleOf(part, part.opening.share));
    const physics::OpenableForm form = formOf(part);
    return physics::openedBy(form, part.opening.share * form.highest);
}
