#include "part_bodies.h"

#include <algorithm>

#include "../moving_piece.h"
#include "../openable_part.h"
#include "../pad_and_pencil.h"
#include "../styles/studio/geometry.h"

namespace {
bool isSame(Vec3 a, Vec3 b) {
    return a.x == b.x && a.y == b.y && a.z == b.z;
}

template <class Kept>
void makeRoomFor(std::vector<Kept>& kept, size_t most) {
    if (kept.size() < most) return;
    kept.erase(std::min_element(kept.begin(), kept.end(),
                                [](const Kept& a, const Kept& b) { return a.usedAt < b.usedAt; }));
}

}

const Body& PartBodies::bodyOf(const Part& part) {
    const size_t kMostKept = 4;
    std::vector<KeptBody>& kept = bodiesOfPart_[part.id];
    auto found = std::find_if(kept.begin(), kept.end(), [&](const KeptBody& known) { return isAsKept(known, part); });
    if (found == kept.end()) {
        makeRoomFor(kept, kMostKept);
        kept.push_back({part, part.followsArm ? armJoints_ : std::vector<double>{}, makeBody(part), 0});
        found = kept.end() - 1;
    }
    found->usedAt = ++uses_;
    const Vec3 way = Vec3{part.xMetres, part.yMetres, part.upMetres} -
                     Vec3{found->part.xMetres, found->part.yMetres, found->part.upMetres};
    if (isSame(way, {})) return found->body;

    KeptBody moved{part, found->armJoints, found->body.movedBy(way), found->usedAt};
    makeRoomFor(kept, kMostKept);
    kept.push_back(std::move(moved));
    return kept.back().body;
}

bool PartBodies::isAsKept(const KeptBody& kept, const Part& part) const {
    const Part& known = kept.part;
    return known.shape == part.shape && known.stl == part.stl && known.robot == part.robot &&
           known.followsArm == part.followsArm && known.joints == part.joints && isSame(known.sizeMetres, part.sizeMetres) &&
           isSame(known.turnDegrees, part.turnDegrees) && isOpenAlike(known, part) && (!part.followsArm || kept.armJoints == armJoints_);
}

Body PartBodies::movingPieceOf(const Part& part) {
    Body body;
    body.add(PlacedSolid(solidOf(part, PieceOfPart::Moving), worldFromPart(part, 0) * physics::matrixOf(movingPoseOf(part))));
    return body;
}

Body PartBodies::makeBody(const Part& part) {
    const Mat4 place = worldFromPart(part, 0);
    if (hasMovingPiece(part)) {
        Body body = movingPieceOf(part);
        body.add(PlacedSolid(solidOf(part), place));
        return body;
    }
    Body body;
    if (part.shape != PartShape::Robot) {
        const bool hasStand = part.shape == PartShape::Table && tableFormOf(part.sizeMetres).isOpenBelow();
        body.add(PlacedSolid(solidOf(part), place * translation(middleOfMesh(part))));
        if (hasStand) body.add(PlacedSolid(solidOf(part, PieceOfPart::Stand), place));
        if (part.shape == PartShape::Pencil) body.add(PlacedSolid(solidOf(part, PieceOfPart::Stick), place * physics::matrixOf(pencilForm().stick)));
        return body;
    }
    const RobotModel& robot = *part.robot;
    const std::vector<Mat4> links = robot.linkPoses(part.followsArm ? armJoints_ : part.joints);
    for (const RobotModel::Piece& piece : robot.pieces) {
        body.add(PlacedSolid(robot.solidOf(piece), place * links[piece.link] * piece.linkFromMesh));
    }
    return body;
}

std::shared_ptr<const Solid> PartBodies::solidOf(const Part& part, PieceOfPart piece) {
    const size_t kMostKept = 256;
    const PartMeshKey key = meshKeyOf(part, piece);
    const Vec3 stretch = stretchOfMesh(part);
    const auto known = std::find_if(solids_.begin(), solids_.end(), [&](const KeptSolid& kept) {
        return kept.key == key && isSame(kept.stretch, stretch);
    });
    if (known != solids_.end()) {
        known->usedAt = ++uses_;
        return known->solid;
    }
    const std::shared_ptr<const Solid> natural =
        part.stl ? part.stl->solid : std::make_shared<const Solid>(studio::makeWelded(makeMeshFor(key)));
    const bool isStretched = !isSame(stretch, {1, 1, 1});
    makeRoomFor(solids_, kMostKept);
    solids_.push_back(
        {key, stretch, isStretched ? std::make_shared<const Solid>(*natural, stretch) : natural, ++uses_, part.stl});
    return solids_.back().solid;
}
