#include "openable.h"

#include <cmath>

#include "hollow.h"

namespace physics {

namespace {

// The dry friction, as a share of the most that the weight of what turns can do at its hinge on earth. Above 1 a lid stays
// at any angle. Below, a door opens by itself once the cabinet leans by more than the arc sine of this. Guesses.
const double kLidFrictionPerWeightTorque = 1.25, kDoorFrictionPerWeightTorque = 0.25;
// Of a drawer, as a share of what presses on its rails. Published: wood that slides on wood, the mean of four pairs of chestnut
// (mdpi.com/1999-4907/13/7/1078; 0.47 before it slides, but here one number is for both). Printed parts on each other are at 0.12
// to 0.38 before they slide (doi.org/10.1177/1464420720978997).
const double kDrawerFrictionPerRailForce = 0.36;

// Light and stiff, measured with the SO-101 that opens each of the three by its handle, 12 cm wide and of plastic. With half the
// friction a lid still stays where the arm lets go of it, 55 degrees up, and falls shut from below 51; with a quarter it fell.
// With five times the friction a lid and a door stay at any angle, however the thing leans, and so with 25 % to spare. The arm
// opens those as well, but only while they are anchored: loose ones it tips or drags along.
double frictionScaleOf(Moves moves) {
    switch (moves) {
        case Moves::Light:
            return 0.5;
        case Moves::Normal:
            return 1;
        case Moves::Stiff:
            return 5;
    }
}

const Quat kZToY = turnAlong({-M_PI / 2, 0, 0});

void addPieces(BodyPlan& plan, const std::vector<Piece>& pieces, const Pose& at) {
    for (const Piece& piece : pieces) plan.pieces.push_back({piece.shape, at * piece.pose, piece.material});
}

void addHandle(Openable& plan, const Pose& at, const Material& material) {
    const double middleOfBar = kBarHandle.height - kBarHandle.barThickness / 2;
    const double middleOfEnd = (kBarHandle.length - kBarHandle.endThickness) / 2;
    std::vector<Piece> pieces;
    pieces.push_back({cylinder({kBarHandle.barThickness, kBarHandle.barThickness, kBarHandle.length - 2 * kBarHandle.endThickness}),
                      {{0, 0, middleOfBar}, kZToY}, material});
    for (int side : {-1, 1}) {
        pieces.push_back({box({kBarHandle.barThickness, kBarHandle.endThickness, kBarHandle.height}),
                          {{0, side * middleOfEnd, kBarHandle.height / 2}, {}}, material});
    }
    addPieces(plan.moving, pieces, at);
    plan.handle = at * Pose{{0, 0, middleOfBar}, {}};
}

// What turns has to be there already, with its handle.
double maxWeightTorqueAt(const Pose& hinge, const std::vector<Piece>& turning) {
    const double kEarthGravity = 9.81;
    const Mass mass = massOf(turning);
    const Vec3 toCentre = (opposite(hinge) * Pose{mass.centre, {}}).position;
    return mass.kg * kEarthGravity * std::hypot(toCentre.x, toCentre.y);
}

}

Openable openable(const OpenableForm& form, const Material& material, Moves moves) {
    Openable plan;
    addPieces(plan.frame, bin(form.frame.size, form.wall, material).pieces, form.frame.at);
    plan.moving.pieces = {{box(form.front.size), form.front.at, material}};
    if (form.drawer) addPieces(plan.moving, bin(form.drawer->size, form.wall, material).pieces, form.drawer->at);
    addHandle(plan, form.handle, material);
    plan.hinge.inA = plan.hinge.inB = form.hinge;
    plan.hinge.slides = form.slides;
    plan.hinge.lowest = 0;
    plan.hinge.highest = form.highest;
    if (form.slides) {
        plan.hinge.friction.perLoad = kDrawerFrictionPerRailForce * frictionScaleOf(moves);
    } else {
        const double share = form.kind == OpenableKind::BoxWithLid ? kLidFrictionPerWeightTorque : kDoorFrictionPerWeightTorque;
        plan.hinge.friction.dry = share * maxWeightTorqueAt(form.hinge, plan.moving.pieces) * frictionScaleOf(moves);
    }
    return plan;
}

Openable boxWithLid(Vec3 size, double wall, const Material& material) {
    return openable(formOf(OpenableKind::BoxWithLid, size, wall), material);
}

Openable cabinetWithDoor(Vec3 size, double wall, const Material& material) {
    return openable(formOf(OpenableKind::CabinetWithDoor, size, wall), material);
}

Openable cabinetWithDrawer(Vec3 size, double wall, const Material& material) {
    return openable(formOf(OpenableKind::CabinetWithDrawer, size, wall), material);
}

OpenableInWorld addOpenable(World& world, const Openable& plan, const Pose& at, Motion motionOfFrame, double opened) {
    OpenableInWorld added;
    BodyPlan frame = plan.frame;
    frame.motion = motionOfFrame;
    frame.pose = at;
    HingePlan hinge = plan.hinge;
    hinge.bodyA = added.frame = world.add(frame);
    hinge.bodyB = added.moving = world.add(plan.moving);
    hinge.angle = opened;
    added.hinge = world.addHinge(hinge);
    return added;
}

}
