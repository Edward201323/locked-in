#include "control.h"

namespace physics {

namespace {

const double kEarthGravity = 9.81;
const double kPreloadOfButton = 0.5;
const double kSettleSeconds = 0.02;
const double kGreaseOfKnob = 0.05;

}

Control control(const ControlForm& form, const Material& material, double resistance) {
    Control plan;
    plan.base.pieces = {{box(form.base.size), form.base.at, material}};
    plan.moving.pieces = {{cylinder(form.moving.size), form.moving.at, material}};
    HingePlan& hinge = plan.hinge;
    hinge.hingeInA = hinge.hingeInB = form.hinge;
    hinge.slides = form.slides;
    hinge.lowest = form.lowest;
    hinge.highest = form.highest;
    switch (form.kind) {
        case ControlKind::Button: {
            const double preload = kPreloadOfButton * resistance;
            hinge.spring.push = -preload - massOf(plan.moving.pieces).kg * kEarthGravity;
            hinge.spring.perAngle = -(resistance - preload) / form.turnsOnAbove;
            hinge.friction.perSpeed = -hinge.spring.perAngle * kSettleSeconds;
            break;
        }
        case ControlKind::Switch:
            hinge.spring.perAngle = resistance * form.lever / form.highest;
            hinge.friction.perSpeed = hinge.spring.perAngle * kSettleSeconds;
            break;
        case ControlKind::Knob:
            hinge.friction.dry = resistance;
            hinge.friction.perSpeed = kGreaseOfKnob * resistance;
            break;
    }
    return plan;
}

Control control(const ControlForm& form, const Material& material) {
    return control(form, material, resistancesOf(form.kind).common);
}

ControlInWorld addControl(World& world, const Control& plan, const Pose& at, Motion motionOfBase, double share) {
    ControlInWorld added;
    BodyPlan base = plan.base;
    base.motion = motionOfBase;
    base.pose = at;
    HingePlan hinge = plan.hinge;
    hinge.bodyA = added.base = world.add(base);
    hinge.bodyB = added.moving = world.add(plan.moving);
    hinge.angle = hinge.lowest + share * (hinge.highest - hinge.lowest);
    added.hinge = world.addHinge(hinge);
    return added;
}

}
