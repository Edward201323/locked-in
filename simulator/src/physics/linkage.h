#pragma once

#include <algorithm>
#include <limits>
#include <optional>
#include <vector>

#include "hinge_friction.h"
#include "hinge_spring.h"
#include "motor.h"
#include "rigid.h"

namespace physics {

struct Overload {
    struct Protection {
        double driveBefore = 0;
        double seconds = 0;
    };
    double goalAngle = 0, goalAngleBefore = 0;
    double newGoalStep = 0;
    double seconds = 0;
    std::optional<Protection> protection;
    double maxDrive = std::numeric_limits<double>::infinity();
};

struct Hinge {
    int body = 0;
    bool slides = false;
    int parentHinge = -1;
    int baseBody = -1;
    int firstHingeOfTree = 0;
    Pose poseInParent;
    Pose bodyInHinge;
    double mass = 0;
    Vec3 inertia;
    double lowest = 0, highest = 0;
    std::optional<Motor> motor;
    int supply = -1;
    HingeFriction friction;
    HingeSpring spring;
    Goal goal;
    bool isOnPath = false;
    bool givesWay = false;

    double angle = 0, speed = 0;
    double angleBefore = 0;
    int saturatedDriveSign = 0;
    double endStopImpulse = 0;
    double dryFrictionImpulse = 0;
    double drive = 0, motorTorque = 0, frictionTorque = 0;
    std::optional<double> railForceNewtons;
    Overload overload;

    double maxDrive() const { return std::min(motor->maxDrive, overload.maxDrive); }
};

struct Twist {
    Vec3 velocity, spin;
};

struct TreeBase {
    int body = 0;
    Pose pose;
    bool isHeld = false;
    Twist twist;
    double mass = 0;
    Vec3 inertia;
};

class Linkage {
public:
    Linkage(std::vector<Hinge>& hinges, std::vector<int> awake, const std::optional<TreeBase>& base, Vec3 gravity,
            double substepSeconds);

    int count() const { return baseFreedoms_ + static_cast<int>(awake_.size()); }
    int firstLinkWithBody() const { return isLoose() ? baseFreedoms_ - 1 : 0; }
    int firstHinge() const { return baseFreedoms_; }
    int bodyOf(int link) const { return link < baseFreedoms_ ? base_->body : hinge(link).body; }

    void begin();
    bool updateSaturatedMotors();
    void push(int link, Vec3 impulse, Vec3 angularImpulse, bool isFromSameTree);
    void applyEndStopsAndFriction();
    struct EndStop {
        int link = 0;
        double sign = 1, targetSpeed = 0;
    };
    std::optional<EndStop> endStopOf(int link) const;
    double endStopImpulseOf(const EndStop& stop) const { return hinge(stop.link).endStopImpulse * stop.sign; }
    double speedAwayFrom(const EndStop& stop) const { return speeds_[stop.link] * stop.sign; }
    double speedChangeAt(const EndStop& stop, const EndStop& by) const {
        return speedPerImpulse_.at(stop.link, by.link) * stop.sign * by.sign;
    }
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
    Pose pose(int link) const { return next_.poses[link]; }

    // Copy the result to keep it: the next speedChangesFrom or twistChangeFrom of this linkage overwrites it.
    const std::vector<double>& speedChangesFrom(int link, Vec3 impulse, Vec3 angularImpulse) const;
    Twist twistFor(int link, const std::vector<double>& speeds) const;

private:
    struct Placement {
        std::vector<Pose> poses;
        std::vector<Vec3> axes, origins;
        std::vector<Vec3> velocityPerSpeed;
    };
    struct Matrix {
        int size = 0;
        std::vector<double> cells;
        double& at(int row, int column) { return cells[row * size + column]; }
        double at(int row, int column) const { return cells[row * size + column]; }
    };
    struct Momentum {
        Vec3 linear, angularAboutBase;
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
    std::vector<int> awake_, parentLinks_;
    std::optional<TreeBase> base_;
    int baseFreedoms_ = 0;
    Vec3 gravity_;
    double substepSeconds_;

    Placement now_, next_;
    std::vector<double> angles_, anglesBefore_;
    std::vector<double> speeds_, speedsBefore_, endStopImpulsesBefore_;
    std::vector<double> momentumWithoutImpulses_, impulses_;
    std::vector<double> maxDryFrictionImpulses_;
    std::vector<double> outsideImpulsesOnBase_;
    std::vector<Vec3> impulsesOnBodies_;
    Matrix inertiaAfterMove_;
    bool hasInertiaAfterMove_ = false;
    Matrix inertia_, speedPerImpulse_;
    mutable std::vector<double> speedChanges_, impulsePerLink_;
    double energyBefore_ = 0, energyGained_ = 0;
    bool isLed_ = false, isDriven_ = false, isAtEndStop_ = false;
    bool hasSpeedPerImpulse_ = false, hasMoved_ = false, hasDryFriction_ = false, hasRailFriction_ = false, hasSprings_ = false;
};

}
