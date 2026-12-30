#pragma once

#include <algorithm>
#include <cmath>

#include "contact_points.h"
#include "linkage.h"
#include "rigid.h"

namespace physics {

struct SoftContact {
    double speedPerMetre, massScale, impulseScale;
};
SoftContact softContactForSubstep();

struct SolverBody {
    Vec3 velocity, spin;
    double inverseMass = 0;
    Mat3 inverseInertia{{}, {}, {}};
    Vec3 movedSinceSearch, turnedSinceSearch;
    bool isFree = false, isPushed = false;
    bool isSlender = false, isRound = false, isNearSomething = false;
    Vec3 longAxis, longAxisAtSearch;
    Mat3 swungSinceSearch;
    Linkage* linkage = nullptr;
    int link = 0;
    int pushCount = 0;

    Vec3 velocityAt(Vec3 arm) const { return velocity + cross(spin, arm); }
    Vec3 turnAcrossLongAxis() const { return isSlender ? turnedSinceSearch - longAxis * dot(turnedSinceSearch, longAxis) : Vec3{}; }
    void readVelocity() {
        if (!linkage) return;
        const Twist twist = linkage->twist(link);
        velocity = twist.velocity;
        spin = twist.spin;
    }
    void readApproachVelocity() {
        if (!linkage) return;
        const Twist twist = linkage->approachTwist(link);
        velocity = twist.velocity;
        spin = twist.spin;
    }
    void applyImpulse(Vec3 impulse, Vec3 angularImpulse, const SolverBody& other) {
        if (linkage) return linkage->push(link, impulse, angularImpulse, other.linkage == linkage), readVelocity();
        velocity = velocity + impulse * inverseMass;
        spin = spin + inverseInertia * angularImpulse;
        pushCount += isFree;
    }
    void applyAngularImpulse(Vec3 angularImpulse, const SolverBody& other) { applyImpulse({}, angularImpulse, other); }
    void applyImpulseAt(Vec3 impulse, Vec3 arm, double sign, const SolverBody& other) {
        applyImpulse(impulse * sign, cross(arm, impulse) * sign, other);
    }
};

struct ContactRow {
    Vec3 momentA, momentB;
    double gapBeforeMoving = 0;
    double targetSpeed = 0, massScale = 1, impulseScale = 0;
    double normalImpulse = 0, frictionImpulse1 = 0, frictionImpulse2 = 0;
    double frictionChange1 = 0, frictionChange2 = 0;
    bool isActive = true;
    double normalMass = 0;
    Vec3 armA, armB;
    double coupling[ContactPoints::kMost]{};
    double frictionMass11 = 0, frictionMass12 = 0, frictionMass22 = 0;
    double slidingFrictionMass = 0;
    Vec3 spinPerImpulseA, spinPerImpulseB;
    double approachSpeed = 0;
    Vec3 armAAtSearch, armBAtSearch;
    double gapAtSearch = 0;
};

struct SolverContact {
    Vec3 normal;
    int firstRow = 0, rowCount = 0;
    double friction = 0, rollingLeverMetres = 0;
    double pressedAfterSeconds = -1;
    bool mayBounce = false, isCalm = false;
    bool isHinged = false;
    bool hasMasses = false;
    bool isOnEdge = false;
    int bodyA = 0, bodyB = 0, contactIndex = 0;
    double maxImpulse = INFINITY;
    Vec3 tangent1, tangent2;
    double restitution = 0;
    Vec3 rollingImpulse;
    Mat3 rollingMass;

    double gapNow(const ContactRow& row, const SolverBody& solverA, const SolverBody& solverB) const {
        return row.gapBeforeMoving + dot(normal, solverB.movedSinceSearch - solverA.movedSinceSearch) + dot(row.momentB, solverB.turnedSinceSearch) -
               dot(row.momentA, solverA.turnedSinceSearch);
    }
    double separationSpeed(const ContactRow& row, const SolverBody& solverA, const SolverBody& solverB) const {
        return dot(normal, solverB.velocity - solverA.velocity) + dot(row.momentB, solverB.spin) - dot(row.momentA, solverA.spin);
    }
};

struct BodyPairContacts {
    SolverContact *first, *last;
    ContactRow* rows;
    SolverBody &a, &b;
    double speedTolerance;
    int pushCountWhenSolvedA = -1, pushCountWhenSolvedB = -1;

    SolverContact* begin() const { return first; }
    SolverContact* end() const { return last; }
    bool isHinged() const { return first->isHinged; }
    int contactCount() const { return static_cast<int>(last - first); }
    bool hasFriction() const {
        return std::any_of(first, last, [](const SolverContact& contact) { return contact.friction > 0; });
    }
};

void limitSpinAboutLength(SolverBody& solverBody);
void prepare(SolverContact& contact, ContactRow* rows, const SolverBody& a, const SolverBody& b);
void solve(const BodyPairContacts& group, const SoftContact& spring, bool separatesOverlaps, double substepStart);
bool isUnsolved(const BodyPairContacts& group);
bool stillNeedsSolving(BodyPairContacts& group);
bool isHit(const ContactRow& row);
bool isHit(const BodyPairContacts& group);
bool bounce(const BodyPairContacts& group);
bool isPressing(const BodyPairContacts& group);

}
