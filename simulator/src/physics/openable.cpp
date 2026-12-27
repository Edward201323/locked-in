#include "openable.h"

#include <cmath>

#include "hollow.h"

namespace physics {

namespace {

// A bar that is held at both ends, away from what it is on. The SO-101's fingers are 15 mm wide, they open to more than
// 60 mm, and close around the bar with their tips behind it.
const double kHandleLength = 0.05, kHandleHeight = 0.035;
const double kBarThickness = 0.01, kEndThickness = 0.008;

const double kGap = 0.001;  // Between the drawer and what is around it.
const double kWidest = 110 * M_PI / 180;
const double kDrawerComesOut = 0.75;  // Of its depth.

// The dry friction, as a share of the most that the weight of what turns can do at its hinge on earth. Above 1 a lid stays
// at any angle. Below, a door opens by itself once the cabinet leans by more than the arc sine of this. Guesses.
const double kFrictionOfLid = 1.25, kFrictionOfDoor = 0.25;
// Of a drawer, as a share of what presses on its rails. Published: wood that slides on wood, the mean of four pairs of chestnut
// (mdpi.com/1999-4907/13/7/1078; 0.47 before it slides, but here one number is for both). Printed parts on each other are at 0.12
// to 0.38 before they slide (doi.org/10.1177/1464420720978997).
const double kFrictionOfDrawer = 0.36;

const Quat kZToY = turnAlong({-M_PI / 2, 0, 0}), kZToFront = turnAlong({0, -M_PI / 2, 0});

void join(BodyPlan& plan, const std::vector<Piece>& pieces, const Pose& at) {
    for (const Piece& piece : pieces) plan.pieces.push_back({piece.shape, at * piece.pose, piece.material});
}

// It stands on the plane z = 0 of `at`, and its bar goes along y.
void addHandle(Openable& plan, const Pose& at, const Material& material) {
    const double middleOfBar = kHandleHeight - kBarThickness / 2, middleOfEnd = (kHandleLength - kEndThickness) / 2;
    std::vector<Piece> pieces;
    pieces.push_back({cylinder({kBarThickness, kBarThickness, kHandleLength - 2 * kEndThickness}), {{0, 0, middleOfBar}, kZToY}, material});
    for (int side : {-1, 1}) {
        pieces.push_back({box({kBarThickness, kEndThickness, kHandleHeight}), {{0, side * middleOfEnd, kHandleHeight / 2}, {}}, material});
    }
    join(plan.moving, pieces, at);
    plan.handle = at * Pose{{0, 0, middleOfBar}, {}};
}

// Open at the front, where the thickness of a door or of a drawer's front is left free.
BodyPlan cabinet(Vec3 size, double wall, const Material& material) {
    BodyPlan plan;
    join(plan, bin({size.z, size.y, size.x - wall}, wall, material).pieces, {{wall / 2, 0, 0}, kZToFront});
    return plan;
}

// It ends in the middle of the cabinet's floor, or it would scrape over what the cabinet stands on.
Piece frontOf(Vec3 size, double wall, const Material& material) {
    return {box({wall, size.y, size.z - wall / 2}), {{(wall - size.x) / 2, 0, wall / 4}, {}}, material};
}

HingePlan hingeAt(const Pose& at, double highest) {
    HingePlan hinge;
    hinge.inA = hinge.inB = at;
    hinge.lowest = 0, hinge.highest = highest;
    return hinge;
}

// What turns has to be there already, with its handle.
void hang(Openable& plan, const Pose& at, double shareOfWeight) {
    plan.hinge = hingeAt(at, kWidest);
    const double kEarthGravity = 9.81;
    const Mass mass = massOf(plan.moving.pieces);
    const Vec3 toCentre = (opposite(at) * Pose{mass.centre, {}}).position;
    plan.hinge.friction.dry = shareOfWeight * mass.kg * kEarthGravity * std::hypot(toCentre.x, toCentre.y);
}

}

Openable boxWithLid(Vec3 size, double wall, const Material& material) {
    Openable plan;
    const double rim = size.z / 2 - wall;
    join(plan.frame, bin({size.x, size.y, size.z - wall}, wall, material).pieces, {{0, 0, -wall / 2}, {}});
    plan.moving.pieces = {{box({size.x, size.y, wall}), {{0, 0, rim + wall / 2}, {}}, material}};
    addHandle(plan, {{-size.x / 2 + kBarThickness, 0, size.z / 2}, {}}, material);
    hang(plan, {{size.x / 2, 0, rim}, kZToY}, kFrictionOfLid);
    return plan;
}

Openable cabinetWithDoor(Vec3 size, double wall, const Material& material) {
    Openable plan;
    plan.frame = cabinet(size, wall, material);
    plan.moving.pieces = {frontOf(size, wall, material)};
    // Its bar stands upright.
    addHandle(plan, {{-size.x / 2, size.y / 2 - kBarThickness, 0}, kZToFront * turnAlong({0, 0, M_PI / 2})}, material);
    hang(plan, {{-size.x / 2 + wall, -size.y / 2, 0}, {}}, kFrictionOfDoor);
    return plan;
}

Openable cabinetWithDrawer(Vec3 size, double wall, const Material& material) {
    Openable plan;
    plan.frame = cabinet(size, wall, material);
    plan.moving.pieces = {frontOf(size, wall, material)};
    const Vec3 drawer{size.x - 2 * wall - kGap, size.y - 2 * (wall + kGap), size.z - 2 * (wall + kGap)};
    join(plan.moving, bin(drawer, wall, material).pieces, {{-size.x / 2 + wall + drawer.x / 2, 0, 0}, {}});
    addHandle(plan, {{-size.x / 2, 0, 0}, kZToFront}, material);
    plan.hinge = hingeAt({{}, kZToFront}, kDrawerComesOut * drawer.x);
    plan.hinge.slides = true;
    plan.hinge.friction.perLoad = kFrictionOfDrawer;
    return plan;
}

OpenableInWorld addOpenable(World& world, const Openable& plan, const Pose& at, Motion motionOfFrame, double opened) {
    OpenableInWorld added;
    BodyPlan frame = plan.frame;
    frame.motion = motionOfFrame, frame.pose = at;
    HingePlan hinge = plan.hinge;
    hinge.bodyA = added.frame = world.add(frame);
    hinge.bodyB = added.moving = world.add(plan.moving);
    hinge.angle = opened;
    added.hinge = world.addHinge(hinge);
    return added;
}

}
