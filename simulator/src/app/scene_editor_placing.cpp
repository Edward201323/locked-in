#include "scene_editor.h"

#include <cmath>
#include <utility>

#include "../moving_piece.h"
#include "../openable_part.h"

namespace {

const double kSharesOfOpening[] = {0, 0.25, 0.5, 0.75, 1};

Part turnedTowards(const SceneLayout& layout, Part part, int quarterTurns, bool isStandOfPencil) {
    const Part* const arm = layout.arm();
    const double towardsArm = arm ? std::atan2(part.yMetres - arm->yMetres, part.xMetres - arm->xMetres) / kRadiansPerDegree : 0;
    const bool facesArm = hasMovingPiece(part) || part.shape == PartShape::Pad || isStandOfPencil;
    const double facing = facesArm ? std::round(towardsArm) : 0;
    part.turnDegrees.z = std::round(std::remainder(facing + quarterTurns * 90, 360)) + 0.0;
    return part;
}

}

void SceneEditor::takeInHand(PartShape shape) {
    letGoOfPartToPlace();
    const size_t colorBefore = nextColor_;
    std::optional<Part> part = newPartOf(shape);
    if (!part) return;
    notice = {};
    part->id = nextId_;
    partToPlace_ = PartToPlace{*part, 0, colorBefore, "", std::nullopt, "", standOf(*part)};
}

void SceneEditor::letGoOfPartToPlace() {
    if (!partToPlace_) return;
    nextColor_ = partToPlace_->colorBefore;
    partToPlace_.reset();
}

std::string SceneEditor::whyItCannotStand(const Part& part) {
    const auto inTheWay = [&](int id) { return part.name + " does not fit there: " + nameOf(id) + " is in the way."; };
    SceneLayout with = layout_;
    with.parts.push_back(part);
    for (const double share : kSharesOfOpening) {
        Part opened = part;
        opened.opening.share = share;
        const SceneLayout there = isOpenable(part) ? placement_.withChanged(with, opened) : with;
        if (const std::optional<Placement::Pair> pair = placement_.hindrance(layout_, there)) {
            return inTheWay(pair->partId == part.id ? pair->otherId : pair->partId);
        }
        if (!isOpenable(part)) break;
    }
    return whyArmForbids(with);
}

std::string SceneEditor::whyItCannotStand(const Part& part, const Part& onStand) {
    SceneLayout before = layout_;
    before.parts.push_back(onStand);
    SceneLayout with = before;
    with.parts.push_back(part);
    const std::optional<Placement::Pair> pair = placement_.hindrance(before, with);
    return pair ? part.name + " does not fit there: " + nameOf(pair->partId == part.id ? pair->otherId : pair->partId) + " is in the way." : whyArmForbids(with);
}

void SceneEditor::findPlaceForPartToPlace() {
    PartToPlace& held = *partToPlace_;
    if (!held.pointedAt) return;
    Part& stands = held.stand ? *held.stand : held.part;
    stands.xMetres = kPartXMetres.nearestTo(held.pointedAt->x);
    stands.yMetres = kPartYMetres.nearestTo(held.pointedAt->y);
    stands.upMetres = kPartUpMetres.nearestTo(held.pointedAt->z - layout_.floorZ);
    stands = turnedTowards(layout_, stands, held.quarterTurns, held.stand.has_value());
    placement_.setArmJoints(followerJoints());
    const Placement::Landing landing = placement_.landingInside(layout_, stands);
    stands = landing.part;
    held.whyNot = landing.inTheWay ? held.part.name + " does not fit there: " + nameOf(*landing.inTheWay) + " is in the way."
                                   : whyItCannotStand(stands);
    if (!held.stand) return;
    held.part = onStand(held.part, *held.stand);
    if (held.whyNot.empty()) held.whyNot = whyItCannotStand(held.part, *held.stand);
}

void SceneEditor::pointPartToPlaceAt(const std::optional<Vec3>& inRoom) {
    if (!partToPlace_) return;
    partToPlace_->pointedAt = inRoom;
    findPlaceForPartToPlace();
}

void SceneEditor::turnPartToPlace() {
    if (!partToPlace_) return;
    ++partToPlace_->quarterTurns;
    findPlaceForPartToPlace();
}

bool SceneEditor::putPartToPlaceDown() {
    if (!partToPlace_ || refusesToChange()) return false;
    if (!partToPlace_->fits()) {
        notice = {partToPlace_->whyNot, true};
        return false;
    }
    const PartToPlace placed = *std::exchange(partToPlace_, std::nullopt);
    const bool isAdded = addPlaced(placed.part.name, placed.part, placed.stand);
    if (isAdded && !placed.remark.empty()) notice = {"Added " + placed.part.name + ". " + placed.remark, false};
    return isAdded;
}

bool SceneEditor::putPartToPlaceOnFreePlace() {
    if (!partToPlace_ || refusesToChange()) return false;
    const PartToPlace held = *std::exchange(partToPlace_, std::nullopt);
    Part part = held.part;
    part.turnDegrees = {0, 0, held.quarterTurns % 4 * 90.0};
    const bool isAdded = addWhereItIsUseful(part);
    if (!isAdded) nextColor_ = held.colorBefore;
    return isAdded;
}
