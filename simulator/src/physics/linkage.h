#pragma once

#include <limits>
#include <optional>
#include <vector>

#include "hinge_friction.h"
#include "hinge_spring.h"
#include "motor.h"
#include "rigid.h"

namespace physics {

// A hinge, with the body that hangs on it. Or a slide: then its angles are metres, its torques newtons and its spins speeds.
struct Hinge {
    int body = 0;
    bool slides = false;
    int parentHinge = -1;   // The hinge on which its other body hangs, or -1 if that hangs on none.
    int baseBody = -1;    // The body off which all of its tree hangs, or -1 if that always stands still.
    int firstHingeOfTree = 0;     // The first hinge of all that move each other.
    Pose poseInParent;     // Where it is in its other body, or in the room if that always stands still. It turns about its z, or
                      // slides along that.
    Pose bodyInHinge;  // Where the body is in it.
    double mass = 0;
    Vec3 inertia;  // Of the body, about its axes.
    double lowest = 0, highest = 0;
    std::optional<Motor> motor;
    int supply = -1;  // Which one feeds the motor, or -1 if it has its volts for itself.
    HingeFriction friction;
    HingeSpring spring;
    Goal goal;
    bool isOnPath = false;  // It turns as its goal does, whatever is in the way, and past its end stops.
    bool givesWay = false;  // It leaves its path in the step in which something touches its body.

    double angle = 0, speed = 0;
    double angleBefore = 0;  // One step ago.
    int saturatedDriveSign = 0;   // 1 or -1 while the motor does all it can.
    double endStopImpulse = 0;    // Newton metre seconds from the end stops in one part of a step.
    double dryFrictionImpulse = 0;     // The same from its dry friction.
    double drive = 0, motorTorque = 0, frictionTorque = 0;
    std::optional<double> railForceNewtons;  // N, if it slides and that is what its friction goes by. None before its first step.
};

struct Twist {
    Vec3 velocity, spin;
};

// The body off which a tree hangs, if that is not one that always stands still.
struct TreeBase {
    int body = 0;
    Pose pose;
    bool isHeld = false;  // It stands still there for now. What follows counts only if it does not.
    Twist twist;
    double mass = 0;
    Vec3 inertia;
};

// The bodies of one tree of hinges, while a step is worked out. What is solved for is how fast each hinge turns, not how
// each body moves. So no hinge can open, and a push on one body moves all others at once as it must.
//
// A base that nothing holds has six ways to go: along each of the room's axes and about each of them. They come first, one
// after the other, as if they were hinges without a body, but for the last, on which the base hangs. So a link is a hinge or
// one of these ways.
class Linkage {
public:
    Linkage(std::vector<Hinge>& hinges, std::vector<int> awake, const std::optional<TreeBase>& base, Vec3 gravity,
            double substepSeconds);

    int count() const { return baseFreedoms_ + static_cast<int>(awake_.size()); }
    int firstLinkWithBody() const { return isLoose() ? baseFreedoms_ - 1 : 0; }  // All from there on have one.
    int firstHinge() const { return baseFreedoms_; }
    int bodyOf(int link) const { return link < baseFreedoms_ ? base_->body : hinge(link).body; }

    // One part of a step: begin, push as much as in the part before, settle, push until all is right, move, settle, push
    // again, end.
    void begin();
    bool updateSaturatedMotors();  // Which motors do all they can. True if others than before: then a push has another effect.
    // At its centre of mass, and about it. If another body of the same tree pushes, that is pushed the other way as hard.
    void push(int link, Vec3 impulse, Vec3 angularImpulse, bool isFromSameTree);
    void applyEndStopsAndFriction();  // By the end stops and by dry friction.
    struct EndStop {
        int link = 0;
        double sign = 1, targetSpeed = 0;
    };
    std::optional<EndStop> endStopOf(int link) const;
    double endStopImpulseOf(const EndStop& stop) const { return hinge(stop.link).endStopImpulse * stop.sign; }
    double speedAwayFrom(const EndStop& stop) const { return speeds_[stop.link] * stop.sign; }
    double speedChangeAt(const EndStop& stop, const EndStop& by) const { return speedPerImpulse_.at(stop.link, by.link) * stop.sign * by.sign; }
    Twist twistChangeFrom(int link, const EndStop& by) const;
    void addEndStopImpulse(const EndStop& stop, double addedImpulse);
    int parentLink(int link) const { return parentLinks_[link]; }
    void move(bool isPushed);
    void end(bool wasImpact);

    bool isDriven() const { return isDriven_; }
    bool hasOnlySlidesAbove(int link) const;
    bool isLed() const { return isLed_; }
    bool isLoose() const { return baseFreedoms_ > 0; }
    bool isAtEndStop() const { return isAtEndStop_; }
    bool isPushedFromOutside() const;
    double energy() const;
    double energyGained() const { return energyGained_; }
    void removeEnergy(double joules, bool mayBrakeWholeTree);
    void scaleSpeeds(double share, Vec3 commonVelocity);

    Twist twist(int link) const { return twistFor(link, speeds_); }
    Twist approachTwist(int link) const { return twistFor(link, hasSprings_ ? speedsBefore_ : speeds_); }
    Pose pose(int link) const { return next_.poses[link]; }  // Now. The pushes of a part act on it where it was before `move`.

    // What a push would do. It holds until the next question.
    const std::vector<double>& speedChangesFrom(int link, Vec3 impulse, Vec3 angularImpulse) const;
    Twist twistFor(int link, const std::vector<double>& speeds) const;

private:
    struct Placement {
        std::vector<Pose> poses;
        std::vector<Vec3> axes, origins;  // Of the hinges. The axis is the spin that its speed gives, so a slide has none.
        std::vector<Vec3> velocityPerSpeed;        // How fast body i moves for the speed of hinge k, at i * count + k.
    };
    // Square and symmetric.
    struct Matrix {
        int size = 0;
        std::vector<double> cells;
        double& at(int row, int column) { return cells[row * size + column]; }
        double at(int row, int column) const { return cells[row * size + column]; }
    };
    // Of all bodies together.
    struct Momentum {
        Vec3 linear, angularAboutBase;  // The last about the centre of the base.
    };
    Hinge& hinge(int link) { return hinges_[awake_[link - baseFreedoms_]]; }
    const Hinge& hinge(int link) const { return hinges_[awake_[link - baseFreedoms_]]; }
    double massOf(int link) const { return link < baseFreedoms_ ? base_->mass : hinge(link).mass; }
    Vec3 inertiaOf(int link) const { return link < baseFreedoms_ ? base_->inertia : hinge(link).inertia; }
    void place(const std::vector<double>& angles, Placement& placement) const;
    void findInertia(const Placement& placement, Matrix& inertia) const;
    const std::vector<double>& torquesToKeepSpeeds(const Placement& placement, const std::vector<double>& speeds) const;
    const std::vector<double>& accelerations(const Placement& placement, const Matrix& inertia, const std::vector<double>& speeds) const;
    const Matrix& inverseOf(const Matrix& matrix) const;
    double wantedDrive(int link) const;
    void addHingeImpulse(int link, double angularImpulse);
    bool hasRailFriction(int link) const { return hinge(link).slides && hinge(link).friction.perLoad > 0; }
    double railForceOf(int slide) const;
    double springTorque(int link) const;
    void addSpeedChanges(int link, double angularImpulse, std::vector<double>& speeds) const;
    void addSpeedChangesFromAncestors(int link, std::vector<double>& speeds) const;
    void applyEndStops();
    void applyDryFriction();
    static Momentum momentumOf(const Matrix& inertia, const std::vector<double>& speeds);
    static double kineticEnergyOf(const Matrix& inertia, const std::vector<double>& speeds);
    static Vec3 fromBaseToCentre(const Matrix& inertia);
    double energyOf(const Matrix& inertia, const Placement& placement) const;
    double energyLostInHinges() const;
    void addMomentumToWholeTree(const Matrix& inertia, const Momentum& momentum, std::vector<double>& speeds) const;
    void storeHingeSpeeds();
    void moveCentreOfMassFreely();
    void restoreMomentum();

    std::vector<Hinge>& hinges_;
    std::vector<int> awake_, parentLinks_;  // The link above each, or -1.
    std::optional<TreeBase> base_;    // Its pose is the one at which the part began.
    int baseFreedoms_ = 0;                    // Six if the base is loose, or none. The first hinge comes after them.
    Vec3 gravity_;
    double substepSeconds_;

    Placement now_, next_;  // Pushes act on the bodies where they were when the part began.
    std::vector<double> angles_, anglesBefore_;  // Of a loose base: how far it went since the part began.
    std::vector<double> speeds_, speedsBefore_, endStopImpulsesBefore_;
    std::vector<double> momentumWithoutImpulses_, impulses_;
    std::vector<double> maxDryFrictionImpulses_;  // By the dry friction of each hinge.
    std::vector<double> outsideImpulsesOnBase_;  // Only along the ways of a loose base.
    std::vector<Vec3> impulsesOnBodies_;         // Each of them, in this part. Only if something rubs on rails.
    Matrix inertiaAfterMove_;
    bool hasInertiaAfterMove_ = false;
    Matrix inertia_, speedPerImpulse_;  // The speed gained for each newton metre second, with what the motors do about it.
    mutable std::vector<double> speedChanges_, impulsePerLink_;  // The last is what a push does along the way of each link.
    double energyBefore_ = 0, energyGained_ = 0;
    bool isLed_ = false, isDriven_ = false, isAtEndStop_ = false;
    bool hasSpeedPerImpulse_ = false, hasMoved_ = false, hasDryFriction_ = false, hasRailFriction_ = false, hasSprings_ = false;
};

}
