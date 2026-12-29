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
    int above = -1;   // The hinge on which its other body hangs, or -1 if that hangs on none.
    int base = -1;    // The body off which all of its tree hangs, or -1 if that always stands still.
    int tree = 0;     // The first hinge of all that move each other.
    Pose inAbove;     // Where it is in its other body, or in the room if that always stands still. It turns about its z, or
                      // slides along that.
    Pose bodyInside;  // Where the body is in it.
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
    int atMostDrive = 0;   // 1 or -1 while the motor does all it can.
    double stopped = 0;    // Newton metre seconds from the end stops in one part of a step.
    double rubbed = 0;     // The same from its dry friction.
    double drive = 0, motorTorque = 0, frictionTorque = 0;
    std::optional<double> onRails;  // N, if it slides and that is what its friction goes by. None before its first step.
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
            double partSeconds);

    int count() const { return ways_ + static_cast<int>(awake_.size()); }
    int firstWithBody() const { return isLoose() ? ways_ - 1 : 0; }  // All from there on have one.
    int firstHinge() const { return ways_; }
    int bodyOf(int link) const { return link < ways_ ? base_->body : hinge(link).body; }

    // One part of a step: begin, push as much as in the part before, settle, push until all is right, move, settle, push
    // again, end.
    void begin();
    bool settle();  // Which motors do all they can. True if others than before: then a push has another effect.
    // At its centre of mass, and about it. If another body of the same tree pushes, that is pushed the other way as hard.
    void push(int link, Vec3 newtonSeconds, Vec3 turning, bool isFromInside);
    void resist();  // By the end stops and by dry friction.
    struct EndStop {
        int link = 0;
        double sign = 1, wanted = 0;
    };
    std::optional<EndStop> endStopOf(int link) const;
    double stoppedAt(const EndStop& stop) const { return hinge(stop.link).stopped * stop.sign; }
    double speedAt(const EndStop& stop) const { return speeds_[stop.link] * stop.sign; }
    double speedGained(const EndStop& stop, const EndStop& by) const { return gains_.at(stop.link, by.link) * stop.sign * by.sign; }
    Twist twistGained(int link, const EndStop& by) const;
    void pushAtEnd(const EndStop& stop, double added);
    int linkAbove(int link) const { return above_[link]; }
    void move(bool isPushed);
    void end(bool wasBlow);

    bool isDriven() const { return isDriven_; }
    bool goesStraight(int link) const;
    bool isLed() const { return isLed_; }
    bool isLoose() const { return ways_ > 0; }
    bool isStopped() const { return isStopped_; }
    bool isPushedFromOutside() const;
    double energy() const;
    double energyGained() const { return energyGained_; }
    void takeBack(double joules, bool alsoFromWhole);
    void slowDown(double share, Vec3 together);

    Twist twist(int link) const { return twistFor(link, speeds_); }
    Twist approach(int link) const { return twistFor(link, hasSprings_ ? speedsBefore_ : speeds_); }
    Pose pose(int link) const { return next_.poses[link]; }  // Now. The pushes of a part act on it where it was before `move`.

    // What a push would do. It holds until the next question.
    const std::vector<double>& speedsGained(int link, Vec3 newtonSeconds, Vec3 turning) const;
    Twist twistFor(int link, const std::vector<double>& speeds) const;

private:
    struct Places {
        std::vector<Pose> poses;
        std::vector<Vec3> axes, points;  // Of the hinges. The axis is the spin that its speed gives, so a slide has none.
        std::vector<Vec3> levers;        // How fast body i moves for the speed of hinge k, at i * count + k.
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
        Vec3 along, turning;  // The last about the centre of the base.
    };
    Hinge& hinge(int link) { return hinges_[awake_[link - ways_]]; }
    const Hinge& hinge(int link) const { return hinges_[awake_[link - ways_]]; }
    double massOf(int link) const { return link < ways_ ? base_->mass : hinge(link).mass; }
    Vec3 inertiaOf(int link) const { return link < ways_ ? base_->inertia : hinge(link).inertia; }
    void place(const std::vector<double>& angles, Places& places) const;
    void findInertia(const Places& places, Matrix& inertia) const;
    const std::vector<double>& torquesAgainst(const Places& places, const std::vector<double>& speeds) const;
    const std::vector<double>& accelerations(const Places& places, const Matrix& inertia, const std::vector<double>& speeds) const;
    const Matrix& inverseOf(const Matrix& matrix) const;
    double wantedDrive(int link) const;
    void addAt(int link, double newtonMetreSeconds);
    bool rubsOnRails(int link) const { return hinge(link).slides && hinge(link).friction.perLoad > 0; }
    double forceOnRails(int slide) const;
    double springTorque(int link) const;
    void addGains(int link, double newtonMetreSeconds, std::vector<double>& speeds) const;
    void addGainsUpFrom(int link, std::vector<double>& speeds) const;
    void stopAtEnds();
    void rub();
    static Momentum momentumOf(const Matrix& inertia, const std::vector<double>& speeds);
    static double movingOf(const Matrix& inertia, const std::vector<double>& speeds);
    static Vec3 fromBaseToCentre(const Matrix& inertia);
    double energyOf(const Matrix& inertia, const Places& places) const;
    double lostInHinges() const;
    void addAsOne(const Matrix& inertia, const Momentum& momentum, std::vector<double>& speeds) const;
    void turnHinges();
    void flyFreely();
    void keepMomentum();

    std::vector<Hinge>& hinges_;
    std::vector<int> awake_, above_;  // The link above each, or -1.
    std::optional<TreeBase> base_;    // Its pose is the one at which the part began.
    int ways_ = 0;                    // Six if the base is loose, or none. The first hinge comes after them.
    Vec3 gravity_;
    double seconds_;

    Places now_, next_;  // Pushes act on the bodies where they were when the part began.
    std::vector<double> angles_, anglesBefore_;  // Of a loose base: how far it went since the part began.
    std::vector<double> speeds_, speedsBefore_, stoppedBefore_;
    std::vector<double> momentum_, pushed_;
    std::vector<double> mostRubbed_;  // By the dry friction of each hinge.
    std::vector<double> pushedFromOutside_;  // Only along the ways of a loose base.
    std::vector<Vec3> pushedBodies_;         // Each of them, in this part. Only if something rubs on rails.
    Matrix inertiaThere_;
    bool knowsInertiaThere_ = false;
    Matrix inertia_, gains_;  // The speed gained for each newton metre second, with what the motors do about it.
    mutable std::vector<double> gained_, along_;  // The last is what a push does along the way of each link.
    double energyBefore_ = 0, energyGained_ = 0;
    bool isLed_ = false, isDriven_ = false, isStopped_ = false;
    bool hasGains_ = false, hasMoved_ = false, hasDryFriction_ = false, hasRails_ = false, hasSprings_ = false;
};

}
