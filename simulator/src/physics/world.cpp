#include "world.h"

#include <algorithm>
#include <map>
#include <numeric>

namespace physics {

namespace {

// Each step is solved in this many parts, one after the other. The touching points stay the same, unless something spins fast.
const int kSubsteps = 4;
const double kSubstepSeconds = World::kStepSeconds / kSubsteps;

// How things that are inside each other get apart: like on a stiff spring that is damped so much that it never swings.
// If it is much softer, a tall stack of small things buckles on it. If it is stiffer, a stack never quite comes to rest.
const double kContactSpringHertz = 210;
const double kContactDampingRatio = 20;
const double kMaxSeparationSpeed = 0.2;  // m/s
const double kInterlockedMetres = 0.002;  // Arms that are less deep in each other than this are pushed apart.
// Newtons at one point, from an arm on its path against hinges on something that stands still, and from its jaw. What cannot get out of
// the way, as a door along its hinge or a thing between the jaw and the ground, would else be pressed twice as hard in each step until
// it flew off. So the arm goes in.
const double kMaxArmContactNewtons = 100;
const double kWedgedMetresAtStart = 0.0001;
const double kMaxWedgedContactNewtons = 50;
const double kSeparationAcceleration = 20;
const double kTrialSeconds = 1.5;
const double kCalmSpeed = 0.005;
const int kMaxFastStepsOfThing = 3;
const int kCalmStepsToPass = 24;
const double kThrownThingSpeed = 1.1;
const double kThrownArmSpeed = 0.5;
const int kRelaxationRounds = 2;         // With one alone a stack that stands askew goes on swaying.

// Radians per second about its length, for something long and thin that is not round, while it is near something. The least
// push on its edge spins it so fast that its sides go by several times in one step, and then no step finds the right one.
const double kMaxSpinAboutLength = 80;

const double kMinBounceSpeed = 0.05;  // m/s. Slower than that a thing stays down.
const double kFastTurnRadians = 0.05;
const double kMaxRadiansPerRotation = 0.1;
const double kBounceSpeedTolerance = 0.001;    // m/s. A hit that is worked out to this is done.

// A light thing between heavy ones is pushed to and fro, and it takes many rounds until all pushes on it agree. With one alone
// it is pressed deep into what lies under it. What is no more than this many times as heavy counts as alike.
const double kSimilarMassRatio = 1.5;
const double kToleratedShareOfAllowedDepth = 0.03;  // Of the allowed depth. Pushes that let nothing sink deeper than this in one part agree.
const int kMaxRoundsUntilSolved = 16;
const int kMaxEndStops = 4;
const double kDirectSpeedTolerance = 1e-6;
const int kDirectRounds = 2;
const double kDiagonalRegularization = 1e-9;
const double kMinCouplingOfRigidFace = 0.7;
const int kMinFacePoints = 3;
const double kGapSearchSafetyFactor = 1.01;  // More than the search for the nearest points is ever off.
const double kSharpCornerOvershootPerMargin = std::sqrt(3) - 1;  // A real corner sticks out of a rounded one by this share of the margin.
const double kStillSpeed = 0.003;    // m/s, of the fastest point.
const double kStillSecondsUntilAsleep = 0.5;

struct SoftContact {
    double speedPerMetre, massScale, impulseScale;
};

SoftContact softContactForSubstep() {
    const double angularFrequency = 2 * M_PI * kContactSpringHertz;
    const double damping = 2 * kContactDampingRatio + kSubstepSeconds * angularFrequency;
    const double stiffness = kSubstepSeconds * angularFrequency * damping;
    return {angularFrequency / damping, stiffness / (1 + stiffness), 1 / (1 + stiffness)};
}

// How near is as good as touching.
double touchingGap(const Shape& a, const Shape& b) {
    return std::min(0.01 * std::min(a.smallestSide, b.smallestSide), 0.0001);
}

// How deep things may be in each other for a moment without that being seen.
double allowedDepth(double smallestSide) { return std::min(0.001, 0.1 * smallestSide); }

double rollingRadius(const Placed& placed, Vec3 normal) {
    const Vec3 half = placed.shape->half;
    if (placed.shape->kind == Shape::Kind::Ball) return (half.x + half.y + half.z) / 3;
    return touchesWithRoundSide(placed, normal) ? (half.x + half.y) / 2 : 0;
}

bool rollsUnevenly(const Shape& shape) {
    if (shape.kind == Shape::Kind::Ball) return !shape.isRoundBall();
    return shape.kind == Shape::Kind::Cylinder && shape.half.x != shape.half.y;
}

uint64_t pairOf(int pieceA, int pieceB) {
    return static_cast<uint64_t>(std::min(pieceA, pieceB)) << 32 | static_cast<uint64_t>(std::max(pieceA, pieceB));
}

// A symmetric matrix times a vector goes row by row as well.
Mat3 tensorInRoom(const Mat3& turn, Vec3 diagonal) { return scaledColumns(turn, diagonal) * transposed(turn); }

Mat3 inverseOf(const Mat3& m) {
    const Vec3 a = cross(m.y, m.z), b = cross(m.z, m.x), c = cross(m.x, m.y);
    const double determinant = dot(m.x, a);
    if (!(determinant > 0)) return {{}, {}, {}};
    return transposed({a * (1 / determinant), b * (1 / determinant), c * (1 / determinant)});
}

// How a thing turns that nothing holds. Its angular momentum stays as it is in the room. As if two of its main inertias
// were alike, it turns about that and about its third axis, both evenly, which is exact. What is left turns it a little
// about one of the two as well, half of it before and half of it after.
Quat rotatedWithoutTorque(const Quat& turn, Vec3 angularMomentum, Vec3 inverseInertia, double seconds) {
    const double inverse[3]{inverseInertia.x, inverseInertia.y, inverseInertia.z};
    int symmetryAxis = 0;
    double asymmetry = 1e300;
    for (int i = 0; i < 3; ++i) {
        const double difference = std::fabs(inverse[(i + 1) % 3] - inverse[(i + 2) % 3]);
        if (difference < asymmetry) {
            asymmetry = difference;
            symmetryAxis = i;
        }
    }
    const int first = (symmetryAxis + 1) % 3, second = (symmetryAxis + 2) % 3;
    Quat now = turn;
    const auto turnAbout = [&](int axis, double time) {
        const Vec3 ownMomentum = intoAxesOf(mat3Of(now), angularMomentum);
        const double angle = (axis == 0 ? ownMomentum.x : axis == 1 ? ownMomentum.y : ownMomentum.z) * (inverse[axis] - inverse[first]) * time;
        now = now * turnAlong({axis == 0 ? angle : 0, axis == 1 ? angle : 0, axis == 2 ? angle : 0});
    };
    const double perSecond = inverse[symmetryAxis] - inverse[first];
    const double radiansSquared = dot(angularMomentum, angularMomentum) * perSecond * perSecond * seconds * seconds;
    const bool needsSeveral = asymmetry > 0 && radiansSquared > kMaxRadiansPerRotation * kMaxRadiansPerRotation;
    const int rotations = needsSeveral ? static_cast<int>(std::min(std::ceil(std::sqrt(radiansSquared) / kMaxRadiansPerRotation), 100.0)) : 1;
    const double secondsEach = needsSeveral ? seconds / rotations : seconds;
    for (int i = 0; i < rotations; ++i) {
        if (asymmetry > 0) turnAbout(second, secondsEach / 2);
        turnAbout(symmetryAxis, secondsEach);
        if (asymmetry > 0) turnAbout(second, secondsEach / 2);
    }
    return normalized(turnAlong(angularMomentum * (inverse[first] * seconds)) * now);
}

// A body while a step is worked out.
struct SolverBody {
    Vec3 velocity, spin;
    double inverseMass = 0;
    Mat3 inverseInertia{{}, {}, {}};
    Vec3 movedSinceSearch, turnedSinceSearch;  // Since its touching points were last looked for.
    bool isFree = false, isPushed = false;
    // Only for one that is long and thin: which way it points now, and how it came to since that look, without what it
    // turned about its length. A rod that rolls touches the floor below it all the time, not at a point that goes round.
    bool isSlender = false, isRound = false, isNearSomething = false;  // Near something that it may touch.
    Vec3 longAxis, longAxisAtSearch;
    Mat3 swungSinceSearch;
    // Only for one that hangs on a hinge. What pushes it moves all others too, so its speeds are asked for before each use.
    Linkage* linkage = nullptr;
    int link = 0;
    int pushCount = 0;  // Only for one that hangs on none.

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
    // At its centre of mass, and about it.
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

void applyOppositeImpulses(SolverBody& a, SolverBody& b, Vec3 impulse, Vec3 angularImpulseA, Vec3 angularImpulseB) {
    a.applyImpulse(impulse * -1, angularImpulseA * -1, b);
    b.applyImpulse(impulse, angularImpulseB, a);
    const bool areLinksOfOneArm = a.linkage && a.linkage == b.linkage;
    if (areLinksOfOneArm) a.readVelocity();
}

void limitSpinAboutLength(SolverBody& solverBody) {
    if (!solverBody.isSlender || solverBody.isRound || !solverBody.isNearSomething) return;
    const double spinAboutLength = dot(solverBody.spin, solverBody.longAxis);
    solverBody.spin = solverBody.spin + solverBody.longAxis * (std::clamp(spinAboutLength, -kMaxSpinAboutLength, kMaxSpinAboutLength) - spinAboutLength);
}

// What each round of the solver reads comes first, as it then is in as few lines of the processor's memory as can be.
struct ContactRow {
    Vec3 momentA, momentB;    // What a push along the normal turns: the arm times the normal.
    double gapBeforeMoving = 0;
    // While its touch is worked out: how fast the point should open, and what friction would add.
    double targetSpeed = 0, massScale = 1, impulseScale = 0;
    double normalImpulse = 0, frictionImpulse1 = 0, frictionImpulse2 = 0;
    double frictionChange1 = 0, frictionChange2 = 0;
    bool isActive = true;  // Or else its push stays as it is.
    double normalMass = 0;
    Vec3 armA, armB;
    double coupling[ContactPoints::kMost]{};  // How much faster each point of the contact opens for a push at this one.
    double frictionMass11 = 0, frictionMass12 = 0, frictionMass22 = 0;
    double slidingFrictionMass = 0;
    Vec3 spinPerImpulseA, spinPerImpulseB;    // The spin that a push along the normal gives, for each newton second.
    double approachSpeed = 0;
    Vec3 armAAtSearch, armBAtSearch;  // As the step began.
    double gapAtSearch = 0;
};

// Two shapes that touch or are about to.
struct SolverContact {
    Vec3 normal;
    int firstRow = 0, rowCount = 0;
    double friction = 0, rollingLeverMetres = 0;
    double pressedAfterSeconds = -1;  // Seconds since the step began.
    bool mayBounce = false, isCalm = false;
    bool isHinged = false;  // One of the two hangs on a hinge.
    bool hasMasses = false;  // See prepareToPush.
    bool isOnEdge = false;
    int bodyA = 0, bodyB = 0, contactIndex = 0;
    double maxImpulse = INFINITY;  // Newton seconds in one part of a step, at each point.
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

// How two solverBodies go faster for a push on b, and the same against a.
struct VelocityChange {
    Twist a, b;

    Vec3 separationSpeed(Vec3 armA, Vec3 armB) const {
        return b.velocity + cross(b.spin, armB) - a.velocity - cross(a.spin, armA);
    }
};

VelocityChange velocityChangeOf(const SolverBody& a, const SolverBody& b, Vec3 impulse, Vec3 angularImpulseA, Vec3 angularImpulseB) {
    const auto alone = [](const SolverBody& solverBody, Vec3 ownImpulse, Vec3 ownAngularImpulse) {
        if (!solverBody.linkage) return Twist{ownImpulse * solverBody.inverseMass, solverBody.inverseInertia * ownAngularImpulse};
        return solverBody.linkage->twistFor(solverBody.link, solverBody.linkage->speedChangesFrom(solverBody.link, ownImpulse, ownAngularImpulse));
    };
    VelocityChange change{alone(a, impulse * -1, angularImpulseA * -1), alone(b, impulse, angularImpulseB)};
    if (!a.linkage || a.linkage != b.linkage) return change;
    // What pushes one link moves the other.
    const Twist byImpulseOnB = a.linkage->twistFor(a.link, a.linkage->speedChangesFrom(b.link, impulse, angularImpulseB));
    const Twist byImpulseOnA = b.linkage->twistFor(b.link, b.linkage->speedChangesFrom(a.link, impulse * -1, angularImpulseA * -1));
    change.a = {change.a.velocity + byImpulseOnB.velocity, change.a.spin + byImpulseOnB.spin};
    change.b = {change.b.velocity + byImpulseOnA.velocity, change.b.spin + byImpulseOnA.spin};
    return change;
}

// How fast a push must move something to count, for each newton second. A hinge does not give way along its axis.
const double kMinSpeedPerImpulse = 1e-9;

void setFrictionMasses(ContactRow& row, double k11, double k12, double k22) {
    const double determinant = k11 * k22 - k12 * k12;
    row.frictionMass11 = k22 / determinant;
    row.frictionMass22 = k11 / determinant;
    row.frictionMass12 = -k12 / determinant;
    row.slidingFrictionMass = 1 / ((k11 + k22) / 2 + std::hypot((k11 - k22) / 2, k12));
}

void setArms(ContactRow& row, const SolverContact& contact, Vec3 armA, Vec3 armB) {
    row.armA = armA;
    row.armB = armB;
    row.momentA = cross(armA, contact.normal);
    row.momentB = cross(armB, contact.normal);
}

// How fast a push at this point alone moves two that hang on no hinge.
void setRowMasses(ContactRow& row, const SolverContact& contact, const SolverBody& a, const SolverBody& b) {
    const Vec3 armA = row.armA, armB = row.armB;
    row.spinPerImpulseA = a.inverseInertia * row.momentA;
    row.spinPerImpulseB = b.inverseInertia * row.momentB;
    const double masses = a.inverseMass + b.inverseMass;
    row.normalMass = 1 / (masses + dot(row.momentA, row.spinPerImpulseA) + dot(row.momentB, row.spinPerImpulseB));
    const auto coupling = [&](Vec3 along, Vec3 other) {
        return dot(cross(armA, along), a.inverseInertia * cross(armA, other)) +
               dot(cross(armB, along), b.inverseInertia * cross(armB, other));
    };
    const double k11 = masses + coupling(contact.tangent1, contact.tangent1);
    const double k22 = masses + coupling(contact.tangent2, contact.tangent2);
    const double k12 = coupling(contact.tangent1, contact.tangent2);
    setFrictionMasses(row, k11, k12, k22);
}

void setMassesOfFree(SolverContact& contact, ContactRow* rows, const SolverBody& a, const SolverBody& b) {
    for (int i = 0; i < contact.rowCount; ++i) setRowMasses(rows[i], contact, a, b);
    for (int i = 0; i < contact.rowCount; ++i) {
        ContactRow& row = rows[i];
        for (int k = 0; k < contact.rowCount; ++k) {
            row.coupling[k] = a.inverseMass + b.inverseMass + dot(row.momentA, rows[k].spinPerImpulseA) + dot(row.momentB, rows[k].spinPerImpulseB);
        }
    }
    if (contact.rollingLeverMetres > 0) {
        const Mat3 &ofA = a.inverseInertia, &ofB = b.inverseInertia;
        contact.rollingMass = inverseOf({ofA.x + ofB.x, ofA.y + ofB.y, ofA.z + ofB.z});
    }
}

// The same for a contact of which one side, or both, hang on hinges.
void setMassesOfHinged(SolverContact& contact, ContactRow* rows, const SolverBody& a, const SolverBody& b) {
    const auto changeAlong = [&](const ContactRow& row, Vec3 direction) { return velocityChangeOf(a, b, direction, cross(row.armA, direction), cross(row.armB, direction)); };
    for (int i = 0; i < contact.rowCount; ++i) {
        ContactRow& row = rows[i];
        const VelocityChange byNormal = changeAlong(row, contact.normal);
        for (int k = 0; k < contact.rowCount; ++k) {
            row.coupling[k] = dot(contact.normal, byNormal.separationSpeed(rows[k].armA, rows[k].armB));
        }
        row.normalMass = row.coupling[i] > kMinSpeedPerImpulse ? 1 / row.coupling[i] : 0;
        const Vec3 separation1 = changeAlong(row, contact.tangent1).separationSpeed(row.armA, row.armB);
        const Vec3 separation2 = changeAlong(row, contact.tangent2).separationSpeed(row.armA, row.armB);
        const double k11 = dot(contact.tangent1, separation1), k22 = dot(contact.tangent2, separation2);
        const double minimum = kMinSpeedPerImpulse + 1e-6 * (k11 + k22);  // It may be able to go one way only.
        setFrictionMasses(row, k11 + minimum, dot(contact.tangent1, separation2), k22 + minimum);
    }
    if (contact.rollingLeverMetres > 0) {
        Mat3 spinPerAngularImpulse;
        for (Vec3* column : {&spinPerAngularImpulse.x, &spinPerAngularImpulse.y, &spinPerAngularImpulse.z}) {
            const VelocityChange change = velocityChangeOf(a, b, {}, *column, *column);
            *column = change.b.spin - change.a.spin;
        }
        contact.rollingMass = inverseOf(spinPerAngularImpulse);
    }
}

// How a push at each point would move the two. It takes long, and most of what is near never pushes. So it waits until something
// does.
void ensureMasses(SolverContact& contact, ContactRow* rows, const SolverBody& a, const SolverBody& b) {
    if (contact.hasMasses) return;
    contact.hasMasses = true;
    (contact.isHinged ? setMassesOfHinged : setMassesOfFree)(contact, rows, a, b);
}

// What follows from the arms and from how the two bodies stand.
void prepare(SolverContact& contact, ContactRow* rows, const SolverBody& a, const SolverBody& b) {
    for (int i = 0; i < contact.rowCount; ++i) {
        ContactRow& row = rows[i];
        if (a.isSlender || b.isSlender) {
            const Vec3 armA = a.swungSinceSearch * row.armAAtSearch, armB = b.swungSinceSearch * row.armBAtSearch;
            setArms(row, contact, armA, armB);
            row.gapBeforeMoving = row.gapAtSearch + dot(contact.normal, armB - row.armBAtSearch - armA + row.armAAtSearch) -
                             dot(row.momentB, b.turnAcrossLongAxis()) + dot(row.momentA, a.turnAcrossLongAxis());
        } else {
            setArms(row, contact, row.armAAtSearch, row.armBAtSearch);
            row.gapBeforeMoving = row.gapAtSearch;
        }
    }
    contact.hasMasses = false;
}

void resistRolling(SolverContact& contact, ContactRow* rows, SolverBody& a, SolverBody& b) {
    double totalNormalImpulse = 0;
    int pressingRows = 0;
    for (int i = 0; i < contact.rowCount; ++i) {
        totalNormalImpulse += rows[i].normalImpulse;
        pressingRows += rows[i].normalImpulse > 0;
    }
    const bool liesFlat = contact.isOnEdge && pressingRows > 2;
    if (liesFlat) totalNormalImpulse = 0;
    if (totalNormalImpulse == 0 && dot(contact.rollingImpulse, contact.rollingImpulse) == 0) return;
    if (totalNormalImpulse > 0) ensureMasses(contact, rows, a, b);
    Vec3 wanted = contact.rollingImpulse - contact.rollingMass * (b.spin - a.spin);
    const double maxRollingImpulse = contact.rollingLeverMetres * totalNormalImpulse, size = length(wanted);
    if (size > maxRollingImpulse) wanted = wanted * (maxRollingImpulse / size);
    const Vec3 change = wanted - contact.rollingImpulse;
    contact.rollingImpulse = wanted;
    applyOppositeImpulses(a, b, {}, change, change);
}

// All that touches between the same two bodies, which can have several pieces each. It is worked out together. One after the
// other, the first would get more than their share of a hit, and what lands evenly would go off to the side or turn.
struct BodyPairContacts {
    SolverContact *first, *last;
    ContactRow* rows;  // Of all joints.
    SolverBody &a, &b;
    double speedTolerance;  // m/s. Pushes that agree to this need no more rounds.
    int pushCountWhenSolvedA = -1, pushCountWhenSolvedB = -1;  // How often its two had been pushed when it was last found to agree.

    SolverContact* begin() const { return first; }
    SolverContact* end() const { return last; }
    bool isHinged() const { return first->isHinged; }
    int contactCount() const { return static_cast<int>(last - first); }
    bool hasFriction() const {
        return std::any_of(first, last, [](const SolverContact& contact) { return contact.friction > 0; });
    }
};

// Pushes on b, and against a, that are summed up to be given at once.
struct ImpulseSum {
    Vec3 impulse, angularImpulseA, angularImpulseB;

    void add(const ContactRow& row, Vec3 added) {
        impulse = impulse + added;
        angularImpulseA = angularImpulseA + cross(row.armA, added);
        angularImpulseB = angularImpulseB + cross(row.armB, added);
    }
    void applyTo(const BodyPairContacts& group, double share) const {
        applyOppositeImpulses(group.a, group.b, impulse * share, angularImpulseA * share, angularImpulseB * share);
    }
};

// Each point is asked, at the same moment as the others, what would stop it if it were alone. Of that each gets the same
// share, the one that stops them best together.
void solveFriction(const BodyPairContacts& group) {
    const SolverBody &a = group.a, &b = group.b;
    int rowsWithFriction = 0;
    double wantedWork = 0;
    bool isAnyExcess = false;
    ImpulseSum total, excess;
    for (SolverContact& contact : group) {
        for (int i = 0; i < contact.rowCount; ++i) {
            ContactRow& row = group.rows[contact.firstRow + i];
            row.frictionChange1 = row.frictionChange2 = 0;
            if (row.normalImpulse == 0 && row.frictionImpulse1 == 0 && row.frictionImpulse2 == 0) continue;
            ensureMasses(contact, group.rows + contact.firstRow, a, b);
            ++rowsWithFriction;
            const Vec3 slidingVelocity = b.velocityAt(row.armB) - a.velocityAt(row.armA);
            const double sliding1 = dot(slidingVelocity, contact.tangent1), sliding2 = dot(slidingVelocity, contact.tangent2);
            double wanted1 = row.frictionImpulse1 - row.frictionMass11 * sliding1 - row.frictionMass12 * sliding2;
            double wanted2 = row.frictionImpulse2 - row.frictionMass12 * sliding1 - row.frictionMass22 * sliding2;
            const double maxFriction = contact.friction * row.normalImpulse;
            const bool isSliding = wanted1 * wanted1 + wanted2 * wanted2 > maxFriction * maxFriction;
            if (isSliding) {
                // It slides. What would stop this point does not go straight against the way it slides, but friction must.
                wanted1 = row.frictionImpulse1 - row.slidingFrictionMass * sliding1;
                wanted2 = row.frictionImpulse2 - row.slidingFrictionMass * sliding2;
                const double size = std::sqrt(wanted1 * wanted1 + wanted2 * wanted2);
                if (size > maxFriction) {
                    wanted1 *= maxFriction / size;
                    wanted2 *= maxFriction / size;
                }
                // What it can no longer hold, because less presses on it, is gone whatever the share is.
                const double held = std::sqrt(row.frictionImpulse1 * row.frictionImpulse1 + row.frictionImpulse2 * row.frictionImpulse2);
                if (held > maxFriction) {
                    const double kept = maxFriction / held;
                    isAnyExcess = true;
                    excess.add(row, contact.tangent1 * (row.frictionImpulse1 * (kept - 1)) + contact.tangent2 * (row.frictionImpulse2 * (kept - 1)));
                    row.frictionImpulse1 *= kept;
                    row.frictionImpulse2 *= kept;
                }
            }
            row.frictionChange1 = wanted1 - row.frictionImpulse1;
            row.frictionChange2 = wanted2 - row.frictionImpulse2;
            total.add(row, contact.tangent1 * row.frictionChange1 + contact.tangent2 * row.frictionChange2);
            wantedWork -= sliding1 * row.frictionChange1 + sliding2 * row.frictionChange2;
        }
    }
    if (rowsWithFriction == 0) return;
    double share = 1;
    if (rowsWithFriction > 1) {
        const VelocityChange change = velocityChangeOf(a, b, total.impulse, total.angularImpulseA, total.angularImpulseB);
        const double workOfTotal = dot(total.impulse, change.b.velocity - change.a.velocity) + dot(total.angularImpulseB, change.b.spin) -
                              dot(total.angularImpulseA, change.a.spin);
        if (workOfTotal > 0) share = std::clamp(wantedWork / workOfTotal, 1.0 / rowsWithFriction, 1.0);
    }
    for (const SolverContact& contact : group) {
        for (ContactRow* row = group.rows + contact.firstRow; row < group.rows + contact.firstRow + contact.rowCount; ++row) {
            row->frictionImpulse1 += share * row->frictionChange1;
            row->frictionImpulse2 += share * row->frictionChange2;
        }
    }
    if (isAnyExcess) excess.applyTo(group, 1);
    total.applyTo(group, share);
}

const int kMaxDirectRows = ContactPoints::kMost + kMaxEndStops;

struct DirectRow {
    double impulse = 0, maxImpulse = INFINITY, missingSpeed = 0, impulseScale = 0;
    double coupling[kMaxDirectRows];
    ContactRow* row = nullptr;
    Linkage::EndStop stop;
};

void solveDirectly(const SolverContact& contact, ContactRow* rows, SolverBody& a, SolverBody& b) {
    DirectRow direct[kMaxDirectRows];
    int count = 0;
    const auto isPressing = [&](int i) { return rows[i].isActive && rows[i].normalImpulse > 0 && rows[i].normalMass > 0; };
    for (int i = 0; i < contact.rowCount; ++i) {
        if (!isPressing(i)) continue;
        ContactRow& row = rows[i];
        DirectRow& pointRow = direct[count++];
        pointRow.row = &row;
        pointRow.impulse = row.normalImpulse;
        pointRow.maxImpulse = contact.maxImpulse;
        pointRow.impulseScale = row.impulseScale / row.massScale * row.coupling[i];
        pointRow.missingSpeed = row.targetSpeed - contact.separationSpeed(row, a, b) - pointRow.impulseScale * row.normalImpulse;
        for (int k = 0, column = 0; k < contact.rowCount; ++k) {
            if (isPressing(k)) pointRow.coupling[column++] = row.coupling[k];
        }
    }
    const int contactRowCount = count;
    const SolverBody& hinged = a.linkage ? a : b;
    Linkage& linkage = *hinged.linkage;
    for (int link = hinged.link; link >= linkage.firstHinge() && count < contactRowCount + kMaxEndStops; link = linkage.parentLink(link)) {
        const std::optional<Linkage::EndStop> stop = linkage.endStopOf(link);
        if (!stop || linkage.endStopImpulseOf(*stop) <= 0) continue;
        DirectRow& endStopRow = direct[count];
        endStopRow.stop = *stop;
        endStopRow.impulse = linkage.endStopImpulseOf(*stop);
        endStopRow.missingSpeed = stop->targetSpeed - linkage.speedAwayFrom(*stop);
        const Twist twistOfStop = linkage.twistChangeFrom(hinged.link, *stop);
        const VelocityChange change = a.linkage ? VelocityChange{twistOfStop, {}} : VelocityChange{{}, twistOfStop};
        for (int i = 0; i <= count; ++i) {
            const ContactRow* const row = direct[i].row;
            direct[i].coupling[count] = endStopRow.coupling[i] =
                row ? dot(contact.normal, change.separationSpeed(row->armA, row->armB)) : linkage.speedChangeAt(*stop, direct[i].stop);
        }
        ++count;
    }
    int unsolved[kMaxDirectRows], unsolvedCount = count;
    std::iota(unsolved, unsolved + count, 0);
    while (unsolvedCount > 1) {
        double matrix[kMaxDirectRows][kMaxDirectRows], changes[kMaxDirectRows];
        for (int i = 0; i < unsolvedCount; ++i) {
            const DirectRow& each = direct[unsolved[i]];
            for (int k = 0; k < unsolvedCount; ++k) matrix[i][k] = each.coupling[unsolved[k]];
            matrix[i][i] += each.impulseScale + kDiagonalRegularization * matrix[i][i];
            changes[i] = each.missingSpeed;
        }
        for (int i = 0; i < unsolvedCount; ++i) {
            for (int below = i + 1; below < unsolvedCount; ++below) {
                const double factor = matrix[below][i] / matrix[i][i];
                for (int k = i; k < unsolvedCount; ++k) matrix[below][k] -= factor * matrix[i][k];
                changes[below] -= factor * changes[i];
            }
        }
        for (int i = unsolvedCount - 1; i >= 0; --i) {
            for (int k = i + 1; k < unsolvedCount; ++k) changes[i] -= matrix[i][k] * changes[k];
            changes[i] /= matrix[i][i];
        }
        double share = 1;
        int stopping = -1;
        const auto limitOf = [&](int i) { return changes[i] < 0 ? 0 : direct[unsolved[i]].maxImpulse; };
        for (int i = 0; i < unsolvedCount; ++i) {
            const double room = limitOf(i) - direct[unsolved[i]].impulse;
            if (std::fabs(changes[i]) * share > std::fabs(room)) {
                share = room / changes[i];
                stopping = i;
            }
        }
        for (int i = 0; i < unsolvedCount; ++i) {
            DirectRow& each = direct[unsolved[i]];
            const double newImpulse = i == stopping ? limitOf(i) : std::clamp(each.impulse + share * changes[i], 0.0, each.maxImpulse), added = newImpulse - each.impulse;
            each.impulse = newImpulse;
            for (int k = 0; k < count; ++k) direct[k].missingSpeed -= (each.coupling[k] + (k == unsolved[i] ? each.impulseScale : 0)) * added;
        }
        if (stopping < 0) break;
        unsolved[stopping] = unsolved[--unsolvedCount];
    }
    double addedImpulse = 0;
    Vec3 angularImpulseA, angularImpulseB;
    for (DirectRow* each = direct; each < direct + count; ++each) {
        if (!each->row) {
            linkage.addEndStopImpulse(each->stop, each->impulse - linkage.endStopImpulseOf(each->stop));
            continue;
        }
        const double added = each->impulse - each->row->normalImpulse;
        each->row->normalImpulse = each->impulse;
        addedImpulse += added;
        angularImpulseA = angularImpulseA + each->row->momentA * added;
        angularImpulseB = angularImpulseB + each->row->momentB * added;
    }
    applyOppositeImpulses(a, b, contact.normal * addedImpulse, angularImpulseA, angularImpulseB);
}

// Pushes at the points of one contact until each opens as fast as it should, or no longer pushes. They are solved together: if
// each were left as the first round makes it, a box would lean towards the corner that comes last. A change that makes no
// point open faster or slower by more than `fine` ends it. False if there was none but such.
bool solveContactInRounds(SolverContact& contact, ContactRow* rows, SolverBody& a, SolverBody& b, int rounds, double speedTolerance) {
    double separationSpeeds[ContactPoints::kMost]{}, impulseBefore[ContactPoints::kMost];
    bool mayPress = false;
    for (int i = 0; i < contact.rowCount; ++i) {
        if (rows[i].isActive) separationSpeeds[i] = contact.separationSpeed(rows[i], a, b);
        impulseBefore[i] = rows[i].normalImpulse;
        mayPress |= rows[i].isActive && (rows[i].normalImpulse > 0 || separationSpeeds[i] < rows[i].targetSpeed);
    }
    if (!mayPress) return false;
    ensureMasses(contact, rows, a, b);
    bool changes = true, hasChanged = false, isAnyAdded = false;
    for (int round = 0; changes && round < (contact.rowCount > 1 ? rounds : 1); ++round) {
        changes = false;
        for (int i = 0; i < contact.rowCount; ++i) {
            ContactRow& row = rows[i];
            if (!row.isActive) continue;
            const double change = -row.normalMass * row.massScale * (separationSpeeds[i] - row.targetSpeed) - row.impulseScale * row.normalImpulse;
            const double newImpulse = std::clamp(row.normalImpulse + change, 0.0, contact.maxImpulse), added = newImpulse - row.normalImpulse;
            if (added == 0) continue;
            isAnyAdded = true;
            changes |= std::fabs(added) * row.coupling[i] > speedTolerance;
            hasChanged |= changes;
            row.normalImpulse = newImpulse;
            for (int k = 0; k < contact.rowCount; ++k) separationSpeeds[k] += row.coupling[k] * added;
        }
    }
    if (!isAnyAdded) return false;
    double addedImpulse = 0;
    Vec3 angularImpulseA, angularImpulseB;
    for (int i = 0; i < contact.rowCount; ++i) {
        const double added = rows[i].normalImpulse - impulseBefore[i];
        addedImpulse += added;
        angularImpulseA = angularImpulseA + rows[i].momentA * added;
        angularImpulseB = angularImpulseB + rows[i].momentB * added;
    }
    applyOppositeImpulses(a, b, contact.normal * addedImpulse, angularImpulseA, angularImpulseB);
    return hasChanged;
}

bool isRigidFace(const SolverContact& contact, const ContactRow* rows) {
    for (int i = 0; i < contact.rowCount; ++i) {
        for (int k = 0; k < i; ++k) {
            const double squaredScale = rows[i].coupling[i] * rows[k].coupling[k];
            if (rows[i].coupling[k] < kMinCouplingOfRigidFace * std::sqrt(squaredScale)) return false;
        }
    }
    return true;
}

bool canSolveDirectly(const BodyPairContacts& group) {
    if (!group.a.linkage == !group.b.linkage) return false;
    const SolverBody& hinged = group.a.linkage ? group.a : group.b;
    const Linkage& linkage = *hinged.linkage;
    if (linkage.isLed() || linkage.isLoose() || !linkage.hasOnlySlidesAbove(hinged.link)) return false;
    return std::all_of(group.begin(), group.end(), [&](SolverContact& contact) {
        if (!contact.isCalm || contact.rowCount < kMinFacePoints) return false;
        ContactRow* const rows = group.rows + contact.firstRow;
        ensureMasses(contact, rows, group.a, group.b);
        return isRigidFace(contact, rows);
    });
}

[[gnu::noinline]] void solveDirectlyInRounds(const BodyPairContacts& group, int rounds) {
    const bool isSingle = group.contactCount() == 1;
    bool isChanging = true;
    for (int round = 0; isChanging && round < (isSingle ? kDirectRounds + 1 : rounds); ++round) {
        isChanging = false;
        for (SolverContact& contact : group) {
            ContactRow* const rows = group.rows + contact.firstRow;
            const bool wasUnsolved = solveContactInRounds(contact, rows, group.a, group.b, 1, kDirectSpeedTolerance);
            if (wasUnsolved && round < kDirectRounds) solveDirectly(contact, rows, group.a, group.b);
            isChanging |= wasUnsolved;
        }
    }
}

bool solveInRounds(const BodyPairContacts& group, int rounds, double speedTolerance) {
    if (group.contactCount() == 1) {
        return solveContactInRounds(*group.first, group.rows + group.first->firstRow, group.a, group.b, rounds, speedTolerance);
    }
    bool changes = true, hasChanged = false;
    for (int round = 0; changes && round < rounds; ++round) {
        changes = false;
        for (SolverContact& contact : group) changes |= solveContactInRounds(contact, group.rows + contact.firstRow, group.a, group.b, 1, speedTolerance);
        hasChanged |= changes;
    }
    return hasChanged;
}

// `separatesOverlaps` is off the second time round. What the spring added to the speed is taken out again then, so that things
// that were inside each other are not thrown.
void solveNormals(const BodyPairContacts& group, const SoftContact& spring, bool separatesOverlaps, double substepStart) {
    bool isAnyActive = false;
    for (SolverContact& contact : group) {
        for (int i = 0; i < contact.rowCount; ++i) {
            ContactRow& row = group.rows[contact.firstRow + i];
            const double gap = contact.gapNow(row, group.a, group.b);
            row.targetSpeed = 0;
            row.massScale = 1;
            row.impulseScale = 0;
            row.isActive = true;
            if (gap > 0) {
                row.targetSpeed = -gap / kSubstepSeconds;           // It may close, but no more than that.
                row.isActive = separatesOverlaps || row.normalImpulse > 0;  // If they have not met yet, that is for the next part.
            } else if (separatesOverlaps) {
                row.targetSpeed = std::min(-gap * spring.speedPerMetre, kMaxSeparationSpeed);
                row.massScale = spring.massScale;
                row.impulseScale = spring.impulseScale;
            }
            isAnyActive |= row.isActive;
            if (contact.pressedAfterSeconds >= 0 || !row.isActive) continue;
            const double speed = contact.separationSpeed(row, group.a, group.b);
            if (speed < row.targetSpeed) {
                contact.pressedAfterSeconds = substepStart + (gap > 0 ? std::min(gap / -speed, kSubstepSeconds) : 0);
            }
        }
    }
    if (!isAnyActive) return;
    const int kRoundsForOneContact = 4, kRoundsForSeveralContacts = 16;
    const int rounds = group.contactCount() > 1 ? kRoundsForSeveralContacts : kRoundsForOneContact;  // Several touches take longer to agree.
    if (group.isHinged() && canSolveDirectly(group)) {
        solveDirectlyInRounds(group, rounds);
    } else {
        solveInRounds(group, rounds, 0);
    }
    for (const SolverContact& contact : group) {
        for (int i = 0; i < contact.rowCount; ++i) {
            if (group.rows[contact.firstRow + i].normalImpulse > 0) group.a.isPushed = group.b.isPushed = true;
        }
    }
}

void solve(const BodyPairContacts& group, const SoftContact& spring, bool separatesOverlaps, double substepStart) {
    group.a.readVelocity();
    group.b.readVelocity();
    for (SolverContact& contact : group) {
        if (contact.rollingLeverMetres > 0) resistRolling(contact, group.rows + contact.firstRow, group.a, group.b);
    }
    solveNormals(group, spring, separatesOverlaps, substepStart);
    if (group.hasFriction()) solveFriction(group);
}

// Whether one more push at one of its points would still make that open or close faster by more than `fine`.
bool isUnsolved(const BodyPairContacts& group) {
    group.a.readVelocity();
    group.b.readVelocity();
    for (const SolverContact& contact : group) {
        for (const ContactRow* row = group.rows + contact.firstRow; row < group.rows + contact.firstRow + contact.rowCount; ++row) {
            const bool isImmovable = contact.isHinged && row->normalMass == 0;
            if (!row->isActive || isImmovable) continue;  // Or no push moves it.
            const double speedLostIfReleased = row->normalImpulse > 0 ? row->normalImpulse / row->normalMass : 0;  // What taking the push away would change.
            const double speedChange = -row->massScale * (contact.separationSpeed(*row, group.a, group.b) - row->targetSpeed) - row->impulseScale * speedLostIfReleased;
            if (speedChange > group.speedTolerance || std::min(-speedChange, speedLostIfReleased) > group.speedTolerance) return true;
        }
    }
    return false;
}

// Most groups agree soon, and then nothing pushes their two any more. Those need not be asked again.
bool stillNeedsSolving(BodyPairContacts& group) {
    if (group.pushCountWhenSolvedA == group.a.pushCount && group.pushCountWhenSolvedB == group.b.pushCount) return false;
    if (isUnsolved(group)) return true;
    if (!group.isHinged()) {
        group.pushCountWhenSolvedA = group.a.pushCount;
        group.pushCountWhenSolvedB = group.b.pushCount;
    }
    return false;
}

// When two things that already touch go much deeper into each other in this step. When one end of a long thing hits, the
// other may slam down so fast that it is deep inside before it counts as touching.
std::optional<double> timeUntilDeep(const Moving& a, const Moving& b, Vec3 normal) {
    const double depth = allowedDepth(std::min(a.placed.shape->smallestSide, b.placed.shape->smallestSide));
    const auto gapAfter = [&](double seconds) {
        return nearest(a.after(seconds), b.after(seconds), normal, {0, true}).gap;
    };
    double early = 0, late = World::kStepSeconds;
    const double last = gapAfter(late);
    if (last >= -depth) return std::nullopt;
    const double allowedGap = std::min(gapAfter(0), 0.0) - depth;
    if (last >= allowedGap) return std::nullopt;
    const int kHalvings = 6;
    for (int i = 0; i < kHalvings; ++i) {
        const double middle = (early + late) / 2;
        (gapAfter(middle) >= allowedGap ? early : late) = middle;
    }
    return early;
}

std::optional<double> timeUntilPassing(const Moving& a, const Moving& b) {
    const double depth = allowedDepth(std::min(a.placed.shape->smallestSide, b.placed.shape->smallestSide));
    const Nearest now = nearest(a.placed, b.placed, {}, {1e300, true});
    const double allowedGap = std::min(now.gap, 0.0) - 2 * depth;
    const std::optional<double> time = timeUntilNearer(a, b, allowedGap, World::kStepSeconds, &now);
    if (!time || nearest(a.after(*time), b.after(*time), now.normal, {1e300, true}).gap > allowedGap + depth) return std::nullopt;
    return time;
}

bool isHit(const ContactRow& row) { return row.normalImpulse > 0 && row.approachSpeed < -kMinBounceSpeed; }

bool isHit(const BodyPairContacts& group) {
    return std::any_of(group.begin(), group.end(), [&](const SolverContact& contact) {
        const ContactRow* const first = group.rows + contact.firstRow;
        return contact.mayBounce && std::any_of(first, first + contact.rowCount, [](const ContactRow& row) { return isHit(row); });
    });
}

// False if it is done.
bool bounce(const BodyPairContacts& group) {
    for (const SolverContact& contact : group) {
        for (ContactRow* row = group.rows + contact.firstRow; row < group.rows + contact.firstRow + contact.rowCount; ++row) {
            row->targetSpeed = -contact.restitution * row->approachSpeed;
            row->massScale = 1;
            row->impulseScale = 0;
            row->isActive = isHit(*row);
        }
    }
    group.a.readVelocity();
    group.b.readVelocity();
    const int kRoundsOfBounce = 16;  // More than to press. A hit is over at once and nothing sets it right later.
    const bool changes = solveInRounds(group, kRoundsOfBounce, kBounceSpeedTolerance);
    if (group.hasFriction()) solveFriction(group);
    return changes;
}

struct MotionState {
    Vec3 velocity, spin;
    Quat turn;
};

struct EnergyMember {
    int body = 0, leader = 0;
    Vec3 velocity, spin;
    bool getsEnergy = false;
};

bool isPressing(const BodyPairContacts& group) {
    return std::any_of(group.begin(), group.end(), [&](const SolverContact& contact) {
        const ContactRow* const row = group.rows + contact.firstRow;
        return std::any_of(row, row + contact.rowCount, [](const ContactRow& each) { return each.normalImpulse > 0; });
    });
}

int firstBodyOf(const Linkage& linkage) { return linkage.bodyOf(linkage.firstLinkWithBody()); }

void groupByEnergy(const std::vector<const BodyPairContacts*>& pressedGroups, bool includesHinged, const std::vector<SolverBody>& solverBodies, std::vector<int>& indexOfBody,
                  std::vector<EnergyMember>& members) {
    for (const EnergyMember& each : members) indexOfBody[each.body] = -1;
    members.clear();
    const auto leaderOf = [&](int at) {
        while (members[at].leader != at) at = members[at].leader = members[members[at].leader].leader;
        return at;
    };
    const auto indexOf = [&](int body) {
        const SolverBody& solverBody = solverBodies[body];
        if (!solverBody.isFree || (solverBody.linkage && (!includesHinged || solverBody.linkage->isDriven()))) return -1;
        if (solverBody.linkage) body = firstBodyOf(*solverBody.linkage);
        if (indexOfBody[body] < 0) {
            indexOfBody[body] = static_cast<int>(members.size());
            members.push_back({body, indexOfBody[body], solverBody.velocity, solverBody.spin, false});
        }
        return indexOfBody[body];
    };
    const auto bringsEnergy = [&](const SolverBody& solverBody) {
        return solverBody.linkage || (!solverBody.isFree && dot(solverBody.velocity, solverBody.velocity) + dot(solverBody.spin, solverBody.spin) > 0);
    };
    for (const BodyPairContacts* const group : pressedGroups) {
        const int indexA = indexOf(group->first->bodyA), indexB = indexOf(group->first->bodyB);
        if (indexA >= 0 && indexB >= 0) {
            const int first = leaderOf(indexA), second = leaderOf(indexB);
            members[std::max(first, second)].leader = std::min(first, second);
        } else if (indexA >= 0 || indexB >= 0) {
            if (bringsEnergy(indexA >= 0 ? group->b : group->a)) members[std::max(indexA, indexB)].getsEnergy = true;
        }
    }
    for (size_t i = 0; i < members.size(); ++i) {
        members[i].leader = leaderOf(static_cast<int>(i));
        if (members[i].getsEnergy) members[members[i].leader].getsEnergy = true;
    }
}

}

Mass massOf(const std::vector<Piece>& pieces) {
    Mass mass;
    for (const Piece& piece : pieces) {
        const Shape& shape = *piece.shape;
        const Mass own = ofDensity(piece.material.density, {shape.volume, shape.centreOfMass, shape.inertiaPerDensity});
        mass = together(mass, movedBy(own, piece.pose));
    }
    return mass;
}

BodyPlan bodyOf(ShapePtr shape, const Pose& pose, const Material& material, Motion motion) {
    BodyPlan plan;
    plan.motion = motion;
    plan.pieces = {{std::move(shape), {}, material}};
    plan.pose = pose;
    return plan;
}

int World::add(const BodyPlan& plan) {
    Body body;
    body.motion = plan.motion;
    if (plan.motion == Motion::OnPath) body.path = plan.path;
    const Pose start = body.path ? body.path(seconds()) : plan.pose;
    if (plan.motion == Motion::Free) {
        const Mass mass = plan.mass ? *plan.mass : massOf(plan.pieces);
        const PrincipalAxes axes = principalAxesOf(mass.inertia);
        body.planInBody = opposite(Pose{mass.centre, axes.turn});
        body.mass = mass.kg;
        body.inverseMass = 1 / mass.kg;
        body.inertia = axes.inertia;
        body.inverseInertia = {1 / axes.inertia.x, 1 / axes.inertia.y, 1 / axes.inertia.z};
        body.hasUniformInertia = axes.inertia.x == axes.inertia.y && axes.inertia.y == axes.inertia.z;
        const Vec3 inertia = axes.inertia;
        const auto [least, most] = std::minmax({inertia.x, inertia.y, inertia.z});
        const Shape& first = *plan.pieces[0].shape;
        body.isRoundCylinder = plan.pieces.size() == 1 && first.kind == Shape::Kind::Cylinder && first.half.x == first.half.y;
        const double kSlender = 20;
        if (most > kSlender * least) {
            body.longAxis = inertia.x == least ? Vec3{1, 0, 0} : inertia.y == least ? Vec3{0, 1, 0} : Vec3{0, 0, 1};
        }
        body.velocity = plan.velocity;
        body.spin = plan.spin;
    }
    const Pose own = start * opposite(body.planInBody);
    body.position = body.positionBefore = own.position;
    body.turn = body.turnBefore = own.turn;

    const int number = bodyCount();
    body.firstPiece = static_cast<int>(pieces_.size());
    body.smallestSide = 1e300;
    for (const Piece& piece : plan.pieces) {
        const Pose inBody = body.planInBody * piece.pose;
        pieces_.push_back({number, piece.shape, inBody.position, mat3Of(inBody.turn), piece.material});
        body.reach = std::max(body.reach, length(inBody.position) + piece.shape->coreReach + piece.shape->margin);
        body.smallestSide = std::min(body.smallestSide, piece.shape->smallestSide);
    }
    bodies_.push_back(std::move(body));
    return number;
}

int World::addSupply(const PowerSupply& supply) {
    supplies_.push_back({supply, supply.volts});
    return static_cast<int>(supplies_.size()) - 1;
}

// By what the motors did at the end of the part before. A motor that gets a share d of the voltage V has the current
// (d V - what it makes itself by turning) / ohms, and takes d of that from the supply. So for all together the amps are
// amps = perVolt V - byTurning, and V = volts - ohms amps. What motors give back while they are turned from outside goes to the
// others, but the supply takes none of it.
void World::updateSupplyVolts() {
    if (supplies_.empty()) return;
    std::vector<double> ampsPerVolt(supplies_.size()), ampsFromTurning(supplies_.size());
    for (const Hinge& hinge : hinges_) {
        if (hinge.supply < 0 || !hinge.motor) continue;
        const double driveAmpsPerVolt = hinge.drive * hinge.motor->ampsPerVolt();
        ampsPerVolt[hinge.supply] += driveAmpsPerVolt * hinge.drive;
        ampsFromTurning[hinge.supply] += driveAmpsPerVolt * hinge.speed / hinge.motor->speedPerVolt;
    }
    for (size_t i = 0; i < supplies_.size(); ++i) {
        const PowerSupply& plan = supplies_[i].plan;
        supplies_[i].volts = std::clamp((plan.volts + plan.ohms * ampsFromTurning[i]) / (1 + plan.ohms * ampsPerVolt[i]), 0.0, plan.volts);
    }
    for (Hinge& hinge : hinges_) {
        if (hinge.supply >= 0 && hinge.motor) hinge.motor->volts = supplies_[hinge.supply].volts;
    }
}

int World::addHinge(const HingePlan& plan) {
    Body& a = bodies_[plan.bodyA];
    Body& b = bodies_[plan.bodyB];
    if (plan.bodyA == plan.bodyB || a.motion == Motion::OnPath || b.motion != Motion::Free || isInTree(b)) return -1;
    const bool isFirstOnBase = (a.motion == Motion::Free || a.isHeld) && !isInTree(a);
    if (isFirstOnBase) a.isTreeBase = true;
    Hinge hinge;
    hinge.body = plan.bodyB;
    hinge.parentHinge = a.hinge;
    hinge.firstHingeOfTree = hingeCount();
    hinge.slides = plan.slides;
    if (a.hinge >= 0) {
        hinge.baseBody = hinges_[a.hinge].baseBody;
        hinge.firstHingeOfTree = hinges_[a.hinge].firstHingeOfTree;
    } else if (a.isTreeBase) {
        hinge.baseBody = plan.bodyA;
        for (const Hinge& other : hinges_) {
            if (other.baseBody == hinge.baseBody) hinge.firstHingeOfTree = other.firstHingeOfTree;
        }
    }
    hinge.poseInParent = isInTree(a) ? a.planInBody * plan.inA : pose(plan.bodyA) * plan.inA;
    hinge.bodyInHinge = opposite(b.planInBody * plan.inB);
    hinge.mass = b.mass;
    hinge.inertia = b.inertia;
    hinge.lowest = plan.lowest;
    hinge.highest = plan.highest;
    hinge.motor = plan.motor;
    hinge.supply = plan.supply;
    hinge.friction = plan.friction;
    hinge.spring = plan.spring;
    hinge.angle = hinge.angleBefore = plan.angle;
    hinge.speed = plan.speed;
    hinge.goal.angle = plan.angle;
    b.hinge = hingeCount();
    b.parentBody = plan.bodyA;
    hinges_.push_back(hinge);

    // Those above it need not be in order in the world, but they are in this list.
    std::vector<int> above;
    for (int i = b.hinge; i >= 0; i = hinges_[i].parentHinge) above.insert(above.begin(), i);
    placeOnHinges(above);
    return b.hinge;
}

std::vector<Linkage> World::linkagesOf(const std::vector<int>& hinges) {
    std::map<int, std::vector<int>> trees;
    for (int hinge : hinges) trees[hinges_[hinge].firstHingeOfTree].push_back(hinge);
    std::vector<Linkage> linkages;
    linkages.reserve(trees.size());
    for (auto& [tree, own] : trees) {
        std::optional<TreeBase> base;
        if (const int number = hinges_[tree].baseBody; number >= 0) {
            const Body& body = bodies_[number];
            base = {number, {body.position, body.turn}, body.motion == Motion::Still, {body.velocity, body.spin}, body.mass, body.inertia};
        }
        linkages.emplace_back(hinges_, std::move(own), base, settings_.gravity, kSubstepSeconds);
    }
    return linkages;
}

// Their bases stay where they are.
void World::placeOnHinges(const std::vector<int>& hinges) {
    for (const Linkage& linkage : linkagesOf(hinges)) {
        for (int link = linkage.firstHinge(); link < linkage.count(); ++link) {
            Body& body = bodies_[linkage.bodyOf(link)];
            body.position = body.positionBefore = linkage.pose(link).position;
            body.turn = body.turnBefore = linkage.pose(link).turn;
            body.velocity = linkage.twist(link).velocity;
            body.spin = linkage.twist(link).spin;
        }
    }
}

void World::letPass(int bodyA, int pieceA, int bodyB, int pieceB) {
    const uint64_t pair = pairOf(bodies_[bodyA].firstPiece + pieceA, bodies_[bodyB].firstPiece + pieceB);
    passing_.insert(std::lower_bound(passing_.begin(), passing_.end(), pair), pair);
}

void World::letPassUntilApart(int baseOfTree) {
    const int count = static_cast<int>(bodies_.size());
    std::vector<int> things;
    for (int other = 0; other < count; ++other) {
        if (other == baseOfTree || bodies_[other].parentBody >= 0 || !areInsideEachOther({baseOfTree, other}, kInterlockedMetres)) continue;
        const bool hasHinges = std::any_of(hinges_.begin(), hinges_.end(), [&](const Hinge& hinge) { return treeOf(hinge.body) == other; });
        if (!hasHinges && carries(other, baseOfTree)) continue;
        if (!hasHinges) things.push_back(other);
        letTreesPass(baseOfTree, other);
    }
    for (int body = 0; body < count; ++body) {
        if (treeOf(body) != baseOfTree) continue;
        for (int other = 0; other < count; ++other) {
            const Body &link = bodies_[body], &thing = bodies_[other];
            const bool isLoose = thing.motion == Motion::Free && !isInTree(thing);
            const std::pair<int, int> both = std::minmax({body, other});
            if (isLoose || body == other || link.parentBody == other || thing.parentBody == body) continue;
            if (std::count(wedgedBodies_.begin(), wedgedBodies_.end(), both) > 0) continue;
            if (nearestOf(body, other).gap < -kWedgedMetresAtStart) wedgedBodies_.push_back(both);
        }
    }
    if (things.empty()) return;
    const auto touchAgain = [&](int thing) {
        const std::pair<int, int> both = std::minmax({baseOfTree, thing});
        passingTrees_.erase(std::find(passingTrees_.begin(), passingTrees_.end(), both));
    };
    for (int thing : things) touchAgain(thing);
    if (!wouldThrow(baseOfTree, things, true)) return;
    for (int thing : things) letTreesPass(baseOfTree, thing);
    const bool fallsAnyway = wouldThrow(baseOfTree, {}, true);
    for (int thing : things) {
        touchAgain(thing);
        const bool isAlone = things.size() == 1;
        if ((!isAlone && !wouldThrow(baseOfTree, {thing}, true)) || (fallsAnyway && !wouldThrow(baseOfTree, {thing}, false))) continue;
        letTreesPass(baseOfTree, thing);
    }
}

void World::keepOnlyTouching(int baseOfTree, const std::vector<int>& things) {
    std::vector<int> bodiesToKeep = things;
    for (int body = 0; body < bodyCount(); ++body) {
        if (treeOf(body) == baseOfTree) bodiesToKeep.push_back(body);
    }
    std::vector<char> stays(bodies_.size());
    for (int body = 0; body < bodyCount(); ++body) {
        const int tree = treeOf(body);
        if (bodies_[body].motion != Motion::Free || stays[tree]) continue;
        stays[tree] = std::count(bodiesToKeep.begin(), bodiesToKeep.end(), body) > 0 || std::any_of(bodiesToKeep.begin(), bodiesToKeep.end(), [&](int each) {
            const std::pair<int, int> trees = std::minmax({tree, treeOf(each)});
            return std::count(passingTrees_.begin(), passingTrees_.end(), trees) == 0 && nearestOf(each, body).gap < kInterlockedMetres;
        });
    }
    const auto isLeftOutPair = [&](const std::pair<int, int>& trees) {
        const bool staysFirst = stays[trees.first], staysSecond = stays[trees.second];
        if (staysFirst != staysSecond) bodies_[staysFirst ? trees.second : trees.first].isLeftOut = true;
        return !staysFirst || !staysSecond;
    };
    passingTrees_.erase(std::remove_if(passingTrees_.begin(), passingTrees_.end(), isLeftOutPair), passingTrees_.end());
    for (int body = 0; body < bodyCount(); ++body) {
        const int tree = treeOf(body);
        if (bodies_[body].motion == Motion::Free && !stays[tree]) bodies_[body].motion = Motion::Still;
        bodies_[body].isLeftOut = bodies_[tree].isLeftOut;
    }
}

bool World::wouldThrow(int baseOfTree, const std::vector<int>& things, bool hasWeight) const {
    World trial = *this;
    trial.keepOnlyTouching(baseOfTree, things);
    if (!hasWeight) trial.settings_.gravity = {};
    for (Hinge& hinge : trial.hinges_) {
        hinge.goal = {hinge.angle, 0};
        hinge.speed = 0;
    }
    for (Body& body : trial.bodies_) body.velocity = body.spin = {};
    const auto speedOf = [](const Body& body) {
        const double travel = length(body.position - body.positionBefore) + length(wayBetween(body.turnBefore, body.turn)) * body.reach;
        return std::max(travel * kStepsPerSecond, length(body.velocity) + length(body.spin) * body.reach);
    };
    std::vector<double> highestPotential(things.size(), -INFINITY);
    std::vector<int> fastSteps(things.size());
    int calmSteps = 0;
    for (int step = 0; step < kTrialSeconds * kStepsPerSecond && calmSteps < kCalmStepsToPass; ++step) {
        trial.step();
        double fastest = 0;
        for (int body = 0; body < bodyCount(); ++body) {
            if (treeOf(body) == baseOfTree) fastest = std::max(fastest, speedOf(trial.bodies_[body]));
        }
        if (fastest > kThrownArmSpeed) return true;
        for (size_t i = 0; i < things.size(); ++i) {
            const Body& thing = trial.bodies_[things[i]];
            const double speed = length(thing.position - thing.positionBefore) * kStepsPerSecond;
            const double potential = -dot(trial.settings_.gravity, thing.position + thing.positionBefore) / 2;
            highestPotential[i] = std::max(highestPotential[i], potential);
            const double squaredSpeedFromPushes = speed * speed - 2 * (highestPotential[i] - potential);
            fastSteps[i] = squaredSpeedFromPushes > kThrownArmSpeed * kThrownArmSpeed ? fastSteps[i] + 1 : 0;
            if (squaredSpeedFromPushes > kThrownThingSpeed * kThrownThingSpeed || fastSteps[i] > kMaxFastStepsOfThing) return true;
            fastest = std::max(fastest, speedOf(thing));
        }
        calmSteps = fastest < kCalmSpeed ? calmSteps + 1 : 0;
    }
    return false;
}

Nearest World::nearestOf(int bodyA, int bodyB) const {
    Nearest closest;
    closest.gap = INFINITY;
    const auto reachOf = [](const Shape& shape) { return shape.kind == Shape::Kind::Floor ? INFINITY : shape.coreReach + 2 * shape.margin; };
    for (int a = bodies_[bodyA].firstPiece; a < pieceCount() && pieces_[a].body == bodyA; ++a) {
        const Placed placedA = moving(pieces_[a]).placed;
        for (int b = bodies_[bodyB].firstPiece; b < pieceCount() && pieces_[b].body == bodyB; ++b) {
            if (std::binary_search(passing_.begin(), passing_.end(), pairOf(std::min(a, b), std::max(a, b)))) continue;
            const Placed placedB = moving(pieces_[b]).placed;
            const double maxDistance = reachOf(*placedA.shape) + reachOf(*placedB.shape) + kInterlockedMetres;
            if (length(placedA.position - placedB.position) > maxDistance) continue;
            const Nearest now = nearest(placedA, placedB, {}, {kInterlockedMetres, true});
            if (now.gap < closest.gap) closest = now;
        }
    }
    return closest;
}

bool World::carries(int body, int base) const {
    const bool isLoose = bodies_[body].motion == Motion::Free;
    if (isInTree(bodies_[body]) || (isLoose && bodies_[base].motion != Motion::Free)) return false;
    const Nearest near = nearestOf(body, base);
    if (isLoose && near.gap < -kInterlockedMetres) return false;
    return near.gap < kInterlockedMetres && dot(near.normal, settings_.gravity) < -0.7 * length(settings_.gravity);
}

void World::pushPassingThingsApart() {
    for (const auto& [first, second] : passingTrees_) {
        const auto isLoose = [this](int body) { return bodies_[body].motion == Motion::Free && !isInTree(bodies_[body]); };
        if (!isLoose(first) && !isLoose(second)) continue;
        const int body = isLoose(first) ? first : second, otherTree = body == first ? second : first;
        Body& thing = bodies_[body];
        Vec3 direction, awayFromPieces;
        double totalDepth = 0;
        for (const PlacedPiece& piece : pieces_) {
            if (treeOf(piece.body) != otherTree) continue;
            const Placed otherPlaced = moving(piece).placed;
            for (int ownPiece = thing.firstPiece; ownPiece < pieceCount() && pieces_[ownPiece].body == body; ++ownPiece) {
                const Nearest near = nearest(otherPlaced, moving(pieces_[ownPiece]).placed, {}, {0, true});
                if (near.gap >= 0) continue;
                totalDepth -= near.gap;
                direction = direction - near.normal * near.gap;
                awayFromPieces = awayFromPieces - (thing.position - otherPlaced.position) * near.gap;
            }
        }
        if (length(direction) < totalDepth / 2) direction = awayFromPieces;
        const Vec3 up = normalize(settings_.gravity * -1);
        direction = normalize(direction - up * std::min(dot(direction, up), 0.0));
        if (totalDepth == 0 || dot(direction, direction) == 0) continue;
        const double speedAlong = dot(thing.velocity, direction);
        const Vec3 sideways = thing.velocity - direction * speedAlong, unwanted = sideways - up * std::min(dot(sideways, up), 0.0);
        const double excessShare = std::max(1 - kMaxSeparationSpeed / std::max(length(unwanted), 1e-9), 0.0);
        const Vec3 wantedChange = direction * std::max(kMaxSeparationSpeed - speedAlong, 0.0) - unwanted * excessShare;
        wake(body);
        thing.velocity = thing.velocity + wantedChange * std::min(kSeparationAcceleration * kStepSeconds / std::max(length(wantedChange), 1e-9), 1.0);
    }
}

int World::bodyInWayOfArmOnPath(int bodyA, int bodyB) const {
    const Body &a = bodies_[bodyA], &b = bodies_[bodyB];
    const bool isLedA = a.isOnPath || givesWay(a), isLedB = b.isOnPath || givesWay(b);
    if (isLedA == isLedB || !isInTree(a) || !isInTree(b)) return -1;
    return isLedA ? bodyB : bodyA;
}

// An arm that goes where it likes pushes others away. One that cannot get out of its way would be pressed through its own end
// stops, so once it is that deep in it, they go through each other.
void World::letPassCrushedArms() {
    for (const Contact& contact : contacts_) {
        if (bodyInWayOfArmOnPath(contact.bodyA, contact.bodyB) < 0) continue;
        const bool isDeep = std::any_of(contact.points.begin(), contact.points.end(),
                                        [](const TouchPoint& push) { return push.gap < -kInterlockedMetres; });
        if (isDeep) letTreesPass(treeOf(contact.bodyA), treeOf(contact.bodyB));
    }
}

void World::releaseTouchedJaws() {
    for (const Contact& contact : contacts_) {
        for (const int body : {contact.bodyA, contact.bodyB}) {
            if (contact.touches && givesWay(bodies_[body])) hinges_[bodies_[body].hinge].isOnPath = false;
        }
    }
}

void World::letTreesPass(int treeA, int treeB) {
    const std::pair<int, int> both = std::minmax({treeA, treeB});
    if (std::count(passingTrees_.begin(), passingTrees_.end(), both) == 0) passingTrees_.push_back(both);
}

int World::treeOf(int body) const {
    while (bodies_[body].parentBody >= 0) body = bodies_[body].parentBody;
    return body;
}

bool World::areInsideEachOther(const std::pair<int, int>& trees, double metres) const {
    std::vector<const PlacedPiece*> ofA, ofB;
    for (const PlacedPiece& piece : pieces_) {
        const int tree = treeOf(piece.body);
        if (tree == trees.first) ofA.push_back(&piece);
        if (tree == trees.second) ofB.push_back(&piece);
    }
    const auto reachOf = [](const Shape& shape) { return shape.coreReach + 2 * shape.margin; };
    for (const PlacedPiece* a : ofA) {
        const Placed placedA = moving(*a).placed;
        for (const PlacedPiece* b : ofB) {
            const Placed placedB = moving(*b).placed;
            if (length(placedA.position - placedB.position) > reachOf(*a->shape) + reachOf(*b->shape)) continue;
            if (nearest(placedA, placedB, {}, {0, true}).gap < -metres) return true;
        }
    }
    return false;
}

void World::endPassingOnceApart() {
    const auto areApart = [this](const std::pair<int, int>& both) { return !areInsideEachOther(both, 0); };
    passingTrees_.erase(std::remove_if(passingTrees_.begin(), passingTrees_.end(), areApart), passingTrees_.end());
    const auto isNoLongerWedged = [this](const std::pair<int, int>& both) {
        const std::pair<int, int> trees = std::minmax({treeOf(both.first), treeOf(both.second)});
        const bool arePassing = std::count(passingTrees_.begin(), passingTrees_.end(), trees) > 0;
        return !arePassing && nearestOf(both.first, both.second).gap >= 0;
    };
    wedgedBodies_.erase(std::remove_if(wedgedBodies_.begin(), wedgedBodies_.end(), isNoLongerWedged), wedgedBodies_.end());
}

void World::wake(int body) {
    bodies_[body].isAsleep = false;
    bodies_[body].stillSeconds = 0;
}

void World::setGoal(int hinge, const Goal& goal) {
    Hinge& own = hinges_[hinge];
    if (goal.angle != own.goal.angle || goal.speed != own.goal.speed) wake(own.body);
    own.goal = goal;
}

void World::setMotor(int hinge, const Motor& motor) {
    hinges_[hinge].motor = motor;
    wake(hinges_[hinge].body);
}

void World::setOnPath(int hinge, bool isOnPath) {
    if (hinges_[hinge].isOnPath == isOnPath) return;
    hinges_[hinge].isOnPath = isOnPath;
    updateBodiesOnPath();
    wake(hinges_[hinge].body);
}

void World::setGivesWay(int hinge, bool givesWay) {
    hinges_[hinge].givesWay = givesWay;
    updateBodiesOnPath();
}

bool World::isTouched(int hinge) const {
    const int body = hinges_[hinge].body;
    return std::any_of(contacts_.begin(), contacts_.end(), [&](const Contact& contact) {
        return contact.touches && (contact.bodyA == body || contact.bodyB == body);
    });
}

void World::updateBodiesOnPath() {
    for (const Hinge& each : hinges_) {
        const bool isAboveOnPath = each.parentHinge >= 0 ? bodies_[hinges_[each.parentHinge].body].isOnPath
                                                   : each.baseBody < 0 || bodies_[each.baseBody].motion == Motion::Still;
        bodies_[each.body].isOnPath = each.isOnPath && !each.givesWay && isAboveOnPath;
    }
}

void World::holdAt(int body, const Pose& pose) {
    Body& held = bodies_[body];
    if ((held.motion != Motion::Free && !held.isHeld) || held.hinge >= 0) return;
    const Pose target = pose * opposite(held.planInBody);
    held.motion = Motion::Still;
    held.isHeld = true;
    held.isAsleep = false;
    held.position = held.positionBefore = target.position;
    held.turn = held.turnBefore = target.turn;
    held.velocity = held.spin = {};
    wakeTreeOn(body);
    for (const Contact& contact : contacts_) {  // What lay on it.
        if (contact.bodyA == body) wake(contact.bodyB);
        if (contact.bodyB == body) wake(contact.bodyA);
    }
}

void World::letGo(int body) {
    Body& own = bodies_[body];
    if (!own.isHeld) return;
    own.motion = Motion::Free;
    own.isHeld = false;
    wake(body);
    wakeTreeOn(body);
}

void World::wakeTreeOn(int base) {
    std::vector<int> treeHinges;
    for (int i = 0; i < hingeCount(); ++i) {
        if (hinges_[i].baseBody == base) {
            treeHinges.push_back(i);
            wake(hinges_[i].body);
        }
    }
    placeOnHinges(treeHinges);
    updateBodiesOnPath();
}

void World::putAt(int hinge, double angle) {
    Hinge& own = hinges_[hinge];
    own.angle = own.angleBefore = own.goal.angle = angle;
    own.speed = own.goal.speed = own.endStopImpulse = own.dryFrictionImpulse = 0;
    std::vector<int> all(hinges_.size());
    std::iota(all.begin(), all.end(), 0);
    placeOnHinges(all);
    wake(own.body);
}

Pose World::pose(int body) const {
    const Body& stored = bodies_[body];
    return Pose{stored.position, stored.turn} * stored.planInBody;
}

Pose World::poseBefore(int body) const {
    const Body& found = bodies_[body];
    return Pose{found.positionBefore, found.turnBefore} * found.planInBody;
}

std::vector<Touch> World::touches() const {
    std::vector<Touch> found;
    for (const Contact& contact : contacts_) {
        if (contact.sinceSeconds < 0) continue;
        Touch touch;
        touch.bodyA = contact.bodyA;
        touch.bodyB = contact.bodyB;
        touch.normal = contact.normal;
        touch.sinceSeconds = contact.sinceSeconds;
        touch.gapMetres = 1e300;
        Vec3 sum;
        double pushed = 0;
        for (int i = 0; i < contact.points.count; ++i) {
            const TouchPoint& push = contact.points[i];
            touch.gapMetres = std::min(touch.gapMetres, push.gap);
            sum = sum + bodies_[contact.bodyA].position + push.armA;
            pushed += push.normalImpulse;
        }
        touch.point = sum * (1.0 / contact.points.count);
        touch.forceNewtons = pushed / kSubstepSeconds;
        found.push_back(touch);
    }
    return found;
}

std::vector<PressedPoint> World::pressedPoints() const {
    std::vector<PressedPoint> found;
    for (const Contact& contact : contacts_) {
        const Body &a = bodies_[contact.bodyA], &b = bodies_[contact.bodyB];
        for (const TouchPoint& push : contact.points) {
            if (push.normalImpulse <= 0) continue;
            const Vec3 separationVelocity = b.velocity + cross(b.spin, push.armB) - a.velocity - cross(a.spin, push.armA);
            found.push_back({contact.bodyA, contact.bodyB, (a.position + push.armA + b.position + push.armB) * 0.5, contact.normal,
                             push.normalImpulse / kSubstepSeconds, push.frictionImpulse * (1 / kSubstepSeconds), contact.friction,
                             separationVelocity - contact.normal * dot(separationVelocity, contact.normal)});
        }
    }
    return found;
}

void World::step() {
    setVelocitiesAlongPaths();
    endPassingOnceApart();
    pushPassingThingsApart();
    std::vector<Moving> pieces = movingPieces();
    std::vector<NearPair> nearPairs = pairsThatAreNear(pieces);
    std::vector<double> expectedTravels;
    for (const Body& body : bodies_) expectedTravels.push_back(maxTravelInStep(body));
    std::vector<SearchState> searches(bodies_.size());
    for (int substep = 0; substep < kSubsteps;) {
        if (substep > 0) pieces = movingPieces();
        findContacts(nearPairs, pieces, searches, substep);
        letPassCrushedArms();
        releaseTouchedJaws();
        wakeTouched();
        substep = moveBodies(substep, searches);
    }
    stopWhatPassedThrough(nearPairs, expectedTravels);
    ++steps_;
    for (Body& body : bodies_) {
        if (!body.path) continue;
        const Pose there = body.path(seconds());
        body.position = there.position;
        body.turn = normalized(there.turn);
    }
    if (settings_.letsThingsSleep) putStillThingsToSleep();
}

void World::setVelocitiesAlongPaths() {
    for (Hinge& hinge : hinges_) hinge.angleBefore = hinge.angle;
    for (Body& body : bodies_) {
        body.positionBefore = body.position;
        body.turnBefore = body.turn;
        if (!body.path) continue;
        const Pose next = body.path((steps_ + 1) * kStepSeconds);
        body.velocity = (next.position - body.position) * kStepsPerSecond;
        body.spin = wayBetween(body.turn, normalized(next.turn)) * kStepsPerSecond;
    }
}

Moving World::moving(const PlacedPiece& piece) const {
    const Body& body = bodies_[piece.body];
    const Mat3 turn = mat3Of(body.turn);
    return {{piece.shape.get(), body.position + turn * piece.position, turn * piece.turn}, body.position, body.velocity,
            body.spin};
}

double World::maxTravelInStep(const Body& body) const {
    const double fallMetres = length(settings_.gravity) * kStepSeconds * kStepSeconds;
    return (length(body.velocity) + length(body.spin) * body.reach) * kStepSeconds + fallMetres;
}

// The pieces of a body come one after the other, so its turn is worked out once.
std::vector<Moving> World::movingPieces() const {
    std::vector<Moving> moving;
    moving.reserve(pieces_.size());
    Mat3 turn;
    for (size_t i = 0; i < pieces_.size(); ++i) {
        const PlacedPiece& piece = pieces_[i];
        const Body& body = bodies_[piece.body];
        if (i == 0 || piece.body != pieces_[i - 1].body) turn = mat3Of(body.turn);
        moving.push_back({{piece.shape.get(), body.position + turn * piece.position, turn * piece.turn}, body.position,
                          body.velocity, body.spin});
    }
    return moving;
}

std::vector<World::NearPair> World::pairsThatAreNear(const std::vector<Moving>& pieces) const {
    struct Bounds {
        Vec3 low, high;
        int piece;
        Vec3 middle;
        double reach;  // From there, with the way ahead.
    };
    std::vector<Bounds> all;
    all.reserve(pieces_.size());
    for (size_t i = 0; i < pieces_.size(); ++i) {
        const PlacedPiece& piece = pieces_[i];
        const Body& body = bodies_[piece.body];
        if (body.isLeftOut) continue;
        Bounds bounds{{-1e300, -1e300, -1e300}, {1e300, 1e300, 1e300}, static_cast<int>(i), {}, 1e100};
        if (piece.shape->kind != Shape::Kind::Floor) {
            const Placed& at = pieces[i].placed;
            const double margin = maxTravelInStep(body) + 2 * touchingGap(*piece.shape, *piece.shape);
            const Vec3 marginOnAllAxes{margin, margin, margin};
            bounds.middle = at.position;
            bounds.reach = piece.shape->reach + margin;
            bounds.high = Vec3{at.farthest({1, 0, 0}).x, at.farthest({0, 1, 0}).y, at.farthest({0, 0, 1}).z} + marginOnAllAxes;
            const bool isSymmetric = piece.shape->kind != Shape::Kind::Polytope;
            if (!isSymmetric) {
                bounds.low = Vec3{at.farthest({-1, 0, 0}).x, at.farthest({0, -1, 0}).y, at.farthest({0, 0, -1}).z} - marginOnAllAxes;
            } else {
                bounds.low = at.position * 2 - bounds.high;  // The others are alike on both sides of their middle.
            }
        }
        all.push_back(bounds);
    }
    std::sort(all.begin(), all.end(), [](const Bounds& a, const Bounds& b) {
        return a.low.x != b.low.x ? a.low.x < b.low.x : a.piece < b.piece;
    });
    const auto areTangled = [this](int bodyA, int bodyB) {
        const std::pair<int, int> trees = std::minmax({treeOf(bodyA), treeOf(bodyB)});
        return std::count(passingTrees_.begin(), passingTrees_.end(), trees) > 0;
    };
    std::vector<uint64_t> found;
    found.reserve(8 * all.size());
    for (size_t i = 0; i < all.size(); ++i) {
        const Body& body = bodies_[pieces_[all[i].piece].body];
        for (size_t j = i + 1; j < all.size() && all[j].low.x <= all[i].high.x; ++j) {
            if (all[i].low.y > all[j].high.y || all[j].low.y > all[i].high.y || all[i].low.z > all[j].high.z ||
                all[j].low.z > all[i].high.z) {
                continue;
            }
            const Vec3 between = all[j].middle - all[i].middle;
            const double reach = all[i].reach + all[j].reach;
            if (dot(between, between) > reach * reach) continue;
            const Body& other = bodies_[pieces_[all[j].piece].body];
            if (body.parentBody == pieces_[all[j].piece].body || other.parentBody == pieces_[all[i].piece].body) continue;
            if (&body == &other || (!canBePushed(body) && !canBePushed(other))) continue;
            // As the rest of its arm, a jaw that gives way goes through what stands still, and no link of its own arm is in its way.
            const bool isYieldingJaw = givesWay(body) || givesWay(other);
            const auto isStillOrOwnArm = [&] {
                return body.motion == Motion::Still || other.motion == Motion::Still ||
                       treeOf(pieces_[all[i].piece].body) == treeOf(pieces_[all[j].piece].body);
            };
            if (isYieldingJaw && isStillOrOwnArm()) continue;
            if (!isMoving(body) && !isMoving(other)) continue;
            const uint64_t pair = pairOf(all[i].piece, all[j].piece);
            if (std::binary_search(passing_.begin(), passing_.end(), pair)) continue;
            if (!passingTrees_.empty() && areTangled(pieces_[all[i].piece].body, pieces_[all[j].piece].body)) continue;
            found.push_back(pair);
        }
    }
    std::sort(found.begin(), found.end());
    std::vector<NearPair> pairs(found.size());
    for (size_t i = 0; i < found.size(); ++i) pairs[i].pair = found[i];
    return pairs;
}

void World::findContacts(std::vector<NearPair>& pairs, const std::vector<Moving>& pieces, std::vector<SearchState>& searches, int substep) {
    thread_local std::vector<Contact> reusedContacts;
    std::vector<Contact>& newContacts = reusedContacts;
    newContacts.clear();
    auto nextOld = contacts_.begin();
    // Between things that both rest nothing changes. Those that were woken in this step are not among the pairs.
    const auto keepOldContactsBefore = [&](uint64_t pair) {
        for (; nextOld != contacts_.end() && nextOld->pair < pair; ++nextOld) {
            if (substep > 0 || (!isMoving(bodies_[nextOld->bodyA]) && !isMoving(bodies_[nextOld->bodyB]))) newContacts.push_back(*nextOld);
        }
    };
    for (NearPair& nearPair : pairs) {
        keepOldContactsBefore(nearPair.pair);
        const bool isKnown = nextOld != contacts_.end() && nextOld->pair == nearPair.pair;
        const Contact* const oldContact = isKnown ? &*nextOld++ : nullptr;
        const PlacedPiece& pieceA = pieces_[nearPair.pair >> 32];
        const PlacedPiece& pieceB = pieces_[nearPair.pair & 0xffffffffu];
        const SearchState &searchA = searches[pieceA.body], &searchB = searches[pieceB.body];
        if (!searchA.isDue && !searchB.isDue) {
            if (oldContact) newContacts.push_back(*oldContact);
            continue;
        }
        const double seconds = (kSubsteps - substep) * kSubstepSeconds, travel = searchA.maxTravel + searchB.maxTravel;
        const double maxGap = maxGapToMeet(pieceA, pieceB, seconds) +
                                 kSharpCornerOvershootPerMargin * (pieceA.shape->margin + pieceB.shape->margin);
        const bool isSurelyFar = substep > 0 && nearPair.gap - (travel - nearPair.travelAtSearch) > kGapSearchSafetyFactor * maxGap;
        if (!isSurelyFar) {
            nearPair.travelAtSearch = travel;
            newContacts.emplace_back();
            if (findContact(nearPair, pieces[nearPair.pair >> 32], pieces[nearPair.pair & 0xffffffffu], oldContact, seconds, newContacts.back())) {
                newContacts.back().presses = substep > 0 && oldContact && oldContact->presses;
                continue;
            }
            newContacts.pop_back();
        }
        if (substep > 0 && oldContact) {
            nearPair.hasSeparated = true;
            nearPair.separatedNormal = oldContact->normal;
        }
    }
    keepOldContactsBefore(UINT64_MAX);
    contacts_.swap(newContacts);
    for (SearchState& search : searches) {
        if (search.isDue) {
            search.isDue = false;
            search.turnedRadians = 0;
        }
    }
}

// Two real surfaces that are farther apart than this cannot touch within `seconds`.
double World::maxGapToMeet(const PlacedPiece& pieceA, const PlacedPiece& pieceB, double seconds) const {
    const Body &a = bodies_[pieceA.body], &b = bodies_[pieceB.body];
    const double fallMetres = length(settings_.gravity) * seconds * seconds;
    const double surfaceSpeed = length(a.spin) * a.reach + length(b.spin) * b.reach;
    return 2 * touchingGap(*pieceA.shape, *pieceB.shape) + fallMetres + (length(a.velocity - b.velocity) + surfaceSpeed) * seconds;
}

// The solver starts from the pushes of the step before. A point that is new, such as when an edge cuts another corner
// off, takes over from the nearest one that is gone.
void World::carryOverImpulses(const Contact& before, Contact& contact) {
    contact.rollingImpulse = before.rollingImpulse;
    bool isCopied[ContactPoints::kMost]{}, hasImpulse[ContactPoints::kMost]{};
    const auto copyImpulses = [&](int from, int to) {
        contact.points[to].normalImpulse = before.points[from].normalImpulse;
        contact.points[to].frictionImpulse = before.points[from].frictionImpulse;
        isCopied[from] = hasImpulse[to] = true;
    };
    for (int i = 0; i < contact.points.count; ++i) {
        for (int k = 0; k < before.points.count; ++k) {
            if (!isCopied[k] && !hasImpulse[i] && before.points[k].feature == contact.points[i].feature) copyImpulses(k, i);
        }
    }
    for (int k = 0; k < before.points.count; ++k) {
        int closest = -1;
        double least = 1e300;
        for (int i = 0; i < contact.points.count; ++i) {
            const double distance = length(contact.points[i].armA - before.points[k].armA);
            if (!hasImpulse[i] && distance < least) {
                least = distance;
                closest = i;
            }
        }
        if (!isCopied[k] && closest >= 0) copyImpulses(k, closest);
    }
}

// `seconds` are those until the step is over.
bool World::findContact(NearPair& pair, const Moving& a, const Moving& b, const Contact* before, double seconds,
                        Contact& contact) const {
    contact.pair = pair.pair;
    contact.pieceA = static_cast<int>(pair.pair >> 32);
    contact.pieceB = static_cast<int>(pair.pair & 0xffffffffu);
    const PlacedPiece& pieceA = pieces_[contact.pieceA];
    const PlacedPiece& pieceB = pieces_[contact.pieceB];
    contact.bodyA = pieceA.body;
    contact.bodyB = pieceB.body;

    const double touchDistance = touchingGap(*pieceA.shape, *pieceB.shape);
    const double fallMetres = length(settings_.gravity) * seconds * seconds;
    const double gapToMeet = maxGapToMeet(pieceA, pieceB, seconds);
    const double maxGap = gapToMeet + kSharpCornerOvershootPerMargin * (pieceA.shape->margin + pieceB.shape->margin);
    const bool wasPressing = before && before->presses;
    Corners corners;
    Nearest closest = nearest(a.placed, b.placed, before ? before->normal : Vec3{0, 0, 0}, {maxGap, !wasPressing}, &corners);
    pair.gap = closest.gap;
    if (closest.gap > maxGap) return false;

    // Things that are about to meet get the points where they will, or else a ball that only passes an edge would hit it.
    // If they only graze each other, it is where they are nearest: a ball that rolls on over the next table is a hair
    // deeper than its edge.
    double meetingSeconds = 0;
    const double closingMetres = (dot(closest.normal, a.velocity - b.velocity) + a.maxRotationSpeedAlong(closest.normal) +
                            b.maxRotationSpeedAlong(closest.normal)) * seconds;
    if (!wasPressing && closest.gap > -touchDistance / 2 && closingMetres > std::max(closest.gap, touchDistance / 10)) {
        // A corner that swings round fast may come and go while the gap as a whole falls. That needs the slower search.
        const double turnRadians = std::max(length(a.spin), length(b.spin)) * seconds;
        const double reach = std::max(bodies_[contact.bodyA].reach, bodies_[contact.bodyB].reach);
        std::optional<double> time;
        if (reach * turnRadians * turnRadians / 8 > allowedDepth(std::min(pieceA.shape->smallestSide, pieceB.shape->smallestSide))) {
            time = timeUntilNearer(a, b, -touchDistance, seconds, &closest, &corners);
        }
        meetingSeconds = time ? *time : timeOfMeeting(a, b, -touchDistance, seconds, closest, corners);
    } else if (rollsUnevenly(*pieceA.shape) || rollsUnevenly(*pieceB.shape) || isSlender(bodies_[contact.bodyA]) ||
               isSlender(bodies_[contact.bodyB])) {
        // The point it stands on moves on while it rolls. With the one from the start of each step an egg would gain height,
        // and a stick that slides over an edge while it turns would sink into it.
        const auto swingSpeed = [&](const Body& body) {
            const Vec3 across = cross(closest.normal, body.spin);
            return body.reach * (isSlender(body) ? std::fabs(dot(across, mat3Of(body.turn) * body.longAxis)) : length(across));
        };
        const double normalSpeed = std::fabs(dot(closest.normal, a.velocity - b.velocity)) + swingSpeed(bodies_[contact.bodyA]) +
                               swingSpeed(bodies_[contact.bodyB]);
        const double maxTravel = std::min(pieceA.shape->smallestSide, pieceB.shape->smallestSide) / 2;
        meetingSeconds = seconds / 2 * normalSpeed > maxTravel ? maxTravel / normalSpeed : seconds / 2;
    }
    Placed placedA = a.after(meetingSeconds), placedB = b.after(meetingSeconds);
    if (meetingSeconds > 0 || !wasPressing) closest = nearest(placedA, placedB, closest.normal, {}, &corners);
    ContactPoints points = contactPoints(placedA, placedB, closest, gapToMeet);
    const auto onlyGrazes = [&](const ContactPoint& point) {
        const Vec3 armA = point.onA - a.centre - a.velocity * meetingSeconds, armB = point.onB - b.centre - b.velocity * meetingSeconds;
        const double separationSpeed = dot(points.normal, b.velocity + cross(b.spin, armB) - a.velocity - cross(a.spin, armA));
        const double depth = allowedDepth(std::min(pieceA.shape->smallestSide, pieceB.shape->smallestSide));
        return point.gap - separationSpeed * meetingSeconds < std::min(pair.gap, 0.0) - depth;
    };
    if (meetingSeconds > 0 && points.count > 0 && std::all_of(points.points, points.points + points.count, onlyGrazes)) {
        meetingSeconds = 0;
        placedA = a.placed;
        placedB = b.placed;
        closest = nearest(placedA, placedB, closest.normal, {}, &corners);
        points = contactPoints(placedA, placedB, closest, gapToMeet);
    }
    if (points.count == 0) return false;

    contact.normal = points.normal;
    contact.friction = frictionBetween(pieceA.material, pieceB.material);
    contact.restitution = restitutionBetween(pieceA.material, pieceB.material);
    const double radiusA = rollingRadius(placedA, points.normal), radiusB = rollingRadius(placedB, points.normal);
    double radius = radiusA > 0 && radiusB > 0 ? std::min(radiusA, radiusB) : std::max(radiusA, radiusB);
    // An edge or a corner is pressed a little flat, and so resists turning too, here as much as a ball of that size. If nothing did,
    // what stands on two of them would rock or spin for minutes. An arm has its own friction.
    if (radius == 0 && !isInTree(bodies_[contact.bodyA]) && !isInTree(bodies_[contact.bodyB])) {
        radius = std::min(pieceA.shape->smallestSide, pieceB.shape->smallestSide) / 2;
        contact.isOnEdge = true;
    }
    contact.rollingLeverMetres = radius * rollingResistanceBetween(pieceA.material, pieceB.material);
    if (before) {
        contact.sinceSeconds = before->sinceSeconds;
        contact.interruptedSteps = before->interruptedSteps;
    }

    const Vec3 centreA = a.centre + a.velocity * meetingSeconds, centreB = b.centre + b.velocity * meetingSeconds;
    for (int i = 0; i < points.count; ++i) {
        const ContactPoint& point = points.points[i];
        TouchPoint push;
        push.feature = point.feature;
        push.armA = point.onA - centreA;
        push.armB = point.onB - centreB;
        const double separationSpeed = dot(contact.normal, b.velocity + cross(b.spin, push.armB) - a.velocity - cross(a.spin, push.armA));
        push.gap = point.gap - separationSpeed * meetingSeconds;
        contact.touches |= push.gap + std::min(separationSpeed, 0.0) * seconds - fallMetres <= touchDistance;
        contact.points.add(push);
    }
    const double kSameSide = 0.7;
    if (before && dot(before->normal, contact.normal) > kSameSide) carryOverImpulses(*before, contact);
    return true;
}

std::vector<int> World::touchingGroups() const {
    std::vector<int> group(bodies_.size());
    std::iota(group.begin(), group.end(), 0);
    const auto leaderOf = [&](int body) {
        while (group[body] != body) body = group[body] = group[group[body]];
        return body;
    };
    const auto join = [&](int bodyA, int bodyB) {
        const int a = leaderOf(bodyA), b = leaderOf(bodyB);
        group[std::max(a, b)] = std::min(a, b);
    };
    for (const Contact& contact : contacts_) {
        const bool bothFree =
            bodies_[contact.bodyA].motion == Motion::Free && bodies_[contact.bodyB].motion == Motion::Free;
        if (contact.touches && bothFree) join(contact.bodyA, contact.bodyB);
    }
    for (const Hinge& hinge : hinges_) {
        const int above = hinge.parentHinge >= 0 ? hinges_[hinge.parentHinge].body : hinge.baseBody;
        if (above >= 0 && bodies_[above].motion == Motion::Free) join(hinge.body, above);
    }
    for (int body = 0; body < bodyCount(); ++body) group[body] = leaderOf(body);
    return group;
}

void World::wakeTouched() {
    const std::vector<int> group = touchingGroups();
    std::vector<bool> isAwake(bodies_.size(), false);
    for (int body = 0; body < bodyCount(); ++body) {
        // Only what moves wakes others. Else two things that nearly touch would keep each other awake for ever.
        const Body& candidate = bodies_[body];
        if (candidate.motion == Motion::Free && !candidate.isAsleep && candidate.stillSeconds == 0) isAwake[group[body]] = true;
    }
    for (const Contact& contact : contacts_) {
        if (!contact.touches) continue;
        for (const auto& [pusher, other] : {std::pair(contact.bodyA, contact.bodyB), std::pair(contact.bodyB, contact.bodyA)}) {
            if (bodies_[pusher].motion != Motion::OnPath || !isMoving(bodies_[pusher])) continue;
            isAwake[group[other]] = true;
            bodies_[other].stillSeconds = 0;
        }
    }
    for (int body = 0; body < bodyCount(); ++body) {
        if (bodies_[body].isAsleep && isAwake[group[body]]) wake(body);
    }
}

int World::moveBodies(int substep, std::vector<SearchState>& searches) {
    static const SoftContact spring = softContactForSubstep();
    thread_local std::vector<SolverBody> reusedBodies;
    thread_local std::vector<SolverContact> reusedContacts;
    thread_local std::vector<ContactRow> reusedRows;
    thread_local std::vector<BodyPairContacts> reusedGroups;
    std::vector<SolverBody>& solverBodies = reusedBodies;
    std::vector<SolverContact>& solverContacts = reusedContacts;
    std::vector<ContactRow>& rows = reusedRows;
    std::vector<BodyPairContacts>& groups = reusedGroups;
    solverContacts.clear();
    rows.clear();
    groups.clear();
    solverBodies.assign(bodies_.size(), {});
    for (size_t i = 0; i < bodies_.size(); ++i) {
        const Body& body = bodies_[i];
        SolverBody& solverBody = solverBodies[i];
        solverBody.velocity = body.velocity;
        solverBody.spin = body.spin;
        solverBody.isFree = body.motion == Motion::Free && !body.isAsleep;
        if (!solverBody.isFree) continue;
        solverBody.inverseMass = body.inverseMass;
        solverBody.inverseInertia = tensorInRoom(mat3Of(body.turn), body.inverseInertia);
        if (isInTree(body)) continue;
        solverBody.isSlender = isSlender(body) && dot(body.spin, body.spin) > 0;
        if (solverBody.isSlender) solverBody.longAxis = solverBody.longAxisAtSearch = mat3Of(body.turn) * body.longAxis;
        solverBody.isRound = body.isRoundCylinder;
    }
    std::vector<int> awakeHinges;
    for (int i = 0; i < hingeCount(); ++i) {
        if (solverBodies[hinges_[i].body].isFree) awakeHinges.push_back(i);
    }
    std::vector<Linkage> linkages = linkagesOf(awakeHinges);
    for (Linkage& linkage : linkages) {
        for (int link = linkage.firstLinkWithBody(); link < linkage.count(); ++link) {
            solverBodies[linkage.bodyOf(link)].linkage = &linkage;
            solverBodies[linkage.bodyOf(link)].link = link;
        }
    }
    bool anyCalm = false;
    for (size_t i = 0; i < contacts_.size(); ++i) {
        const Contact& stored = contacts_[i];
        const SolverBody& a = solverBodies[stored.bodyA];
        const SolverBody& b = solverBodies[stored.bodyB];
        if (!a.isFree && !b.isFree) continue;
        SolverContact& contact = solverContacts.emplace_back();
        contact.bodyA = stored.bodyA;
        contact.bodyB = stored.bodyB;
        contact.contactIndex = static_cast<int>(i);
        contact.firstRow = static_cast<int>(rows.size());
        contact.rowCount = stored.points.count;
        contact.normal = stored.normal;
        contact.tangent1 = normalize(cross(contact.normal, std::fabs(contact.normal.x) < 0.6 ? Vec3{1, 0, 0} : Vec3{0, 1, 0}));
        contact.tangent2 = cross(contact.normal, contact.tangent1);
        contact.friction = stored.friction;
        contact.restitution = stored.restitution;
        contact.rollingLeverMetres = stored.rollingLeverMetres;
        contact.isOnEdge = stored.isOnEdge;
        contact.isHinged = a.linkage || b.linkage;
        const int inWay = bodyInWayOfArmOnPath(contact.bodyA, contact.bodyB);
        const bool isStuck = inWay >= 0 && bodies_[treeOf(inWay)].motion == Motion::Still;
        const bool isWedged = !wedgedBodies_.empty() && std::count(wedgedBodies_.begin(), wedgedBodies_.end(), std::pair<int, int>(std::minmax({contact.bodyA, contact.bodyB}))) > 0;
        if (isStuck || givesWay(bodies_[contact.bodyA]) || givesWay(bodies_[contact.bodyB])) contact.maxImpulse = kMaxArmContactNewtons * kSubstepSeconds;
        if (isWedged) contact.maxImpulse = kMaxWedgedContactNewtons * kSubstepSeconds;
        if (contact.rollingLeverMetres > 0) contact.rollingImpulse = stored.rollingImpulse;
        const double speed = length(a.velocity - b.velocity) + length(a.spin) * bodies_[contact.bodyA].reach +
                             length(b.spin) * bodies_[contact.bodyB].reach;
        contact.mayBounce = speed > kMinBounceSpeed / 2;
        contact.isCalm = contact.isHinged && !contact.mayBounce && length(a.velocity) + length(b.velocity) < kMinBounceSpeed / 2;
        anyCalm |= contact.isCalm;
        for (int k = 0; k < stored.points.count; ++k) {
            const TouchPoint& push = stored.points[k];
            ContactRow& row = rows.emplace_back();
            row.armAAtSearch = push.armA;
            row.armBAtSearch = push.armB;
            row.gapAtSearch = push.gap;
            row.normalImpulse = push.normalImpulse;
            row.frictionImpulse1 = dot(push.frictionImpulse, contact.tangent1);
            row.frictionImpulse2 = dot(push.frictionImpulse, contact.tangent2);
        }
        if (!contact.isHinged) prepare(contact, &rows[contact.firstRow], a, b);
        solverBodies[contact.bodyA].isNearSomething = solverBodies[contact.bodyB].isNearSomething = true;
    }

    if (anyCalm) {
        std::vector<int> heaps(bodies_.size());
        std::iota(heaps.begin(), heaps.end(), 0);
        const auto heapOf = [&](int body) {
            while (heaps[body] != body) body = heaps[body] = heaps[heaps[body]];
            return body;
        };
        for (const SolverContact& contact : solverContacts) {
            if (solverBodies[contact.bodyA].isFree && solverBodies[contact.bodyB].isFree) heaps[heapOf(contact.bodyA)] = heapOf(contact.bodyB);
        }
        std::vector<bool> isShaken(bodies_.size());
        for (const SolverContact& contact : solverContacts) {
            if (contact.mayBounce) isShaken[heapOf(solverBodies[contact.bodyA].isFree ? contact.bodyA : contact.bodyB)] = true;
        }
        for (SolverContact& contact : solverContacts) {
            contact.isCalm = contact.isCalm && !isShaken[heapOf(solverBodies[contact.bodyA].isFree ? contact.bodyA : contact.bodyB)];
        }
    }

    // They are in order already unless a body has several pieces.
    const auto comesFirst = [](const SolverContact& x, const SolverContact& y) { return x.bodyA != y.bodyA ? x.bodyA < y.bodyA : x.bodyB < y.bodyB; };
    if (!std::is_sorted(solverContacts.begin(), solverContacts.end(), comesFirst)) std::stable_sort(solverContacts.begin(), solverContacts.end(), comesFirst);
    for (SolverContact& contact : solverContacts) {
        const bool isSame = !groups.empty() && groups.back().first->bodyA == contact.bodyA && groups.back().first->bodyB == contact.bodyB;
        if (isSame) ++groups.back().last;
        if (isSame) continue;
        const double smallestSide = std::min(bodies_[contact.bodyA].smallestSide, bodies_[contact.bodyB].smallestSide);
        const double fine = kToleratedShareOfAllowedDepth * allowedDepth(smallestSide) / kSubstepSeconds;
        groups.push_back({&contact, &contact + 1, rows.data(), solverBodies[contact.bodyA], solverBodies[contact.bodyB], fine, -1, -1});
    }

    const auto isMuchLighter = [&](int body, int other) {
        return solverBodies[body].isFree && solverBodies[other].isFree && solverBodies[body].inverseMass > kSimilarMassRatio * solverBodies[other].inverseMass;
    };
    std::vector<bool> isSqueezed(bodies_.size());
    for (const BodyPairContacts& group : groups) {
        const int a = group.first->bodyA, b = group.first->bodyB;
        if (group.isHinged()) continue;
        if (isMuchLighter(a, b)) isSqueezed[a] = true;
        if (isMuchLighter(b, a)) isSqueezed[b] = true;
    }

    // What an arm squeezes comes nearer in each part again, because the arm is heavy and driven. That is no blow that is over.
    std::vector<bool> isHeld(bodies_.size());
    for (const SolverContact& contact : solverContacts) {
        if (!contact.isHinged) continue;
        for (int body : {contact.bodyA, contact.bodyB}) isHeld[body] = isHeld[body] || solverBodies[body].isFree;
    }

    // Again after each change of what the motors of a tree do, as a push on it then has another effect.
    const auto settle = [&](auto&& changes) {
        std::vector<const Linkage*> others;
        for (Linkage& linkage : linkages) {
            if (changes(linkage)) others.push_back(&linkage);
        }
        const auto isOther = [&](const SolverBody& solverBody) {
            return solverBody.linkage && std::find(others.begin(), others.end(), solverBody.linkage) != others.end();
        };
        for (SolverContact& contact : solverContacts) {
            SolverBody &a = solverBodies[contact.bodyA], &b = solverBodies[contact.bodyB];
            if (isOther(a) || isOther(b)) prepare(contact, &rows[contact.firstRow], a, b);
        }
    };

    std::vector<MotionState> stateBeforeSubstep(solverBodies.size());
    std::vector<char> isFast(solverBodies.size());
    std::vector<int> places(solverBodies.size(), -1);
    std::vector<const BodyPairContacts*> hits, strong;
    std::vector<EnergyMember> bouncing;
    std::vector<double> gains;
    hits.reserve(groups.size());
    strong.reserve(groups.size());
    bouncing.reserve(solverBodies.size());
    gains.reserve(solverBodies.size());
    const auto twiceTurning = [](const Body& body, const Mat3& axes, Vec3 spin, Vec3 other) {
        const Vec3 own = intoAxesOf(axes, spin), ownOther = intoAxesOf(axes, other);
        return body.inertia.x * own.x * ownOther.x + body.inertia.y * own.y * ownOther.y + body.inertia.z * own.z * ownOther.z;
    };
    const auto twiceMoving = [&](const Body& body, const Quat& turn, Vec3 velocity, Vec3 spin) {
        const double along = body.mass * dot(velocity, velocity);
        return along + (body.hasUniformInertia ? body.inertia.x * dot(spin, spin) : twiceTurning(body, mat3Of(turn), spin, spin));
    };
    const auto keepEnergyOf = [&](size_t first) {
        const auto forEach = [&](auto&& act) {
            for (size_t i = first; i < bouncing.size(); ++i) {
                if (bouncing[i].leader == static_cast<int>(first)) act(bouncing[i], bodies_[bouncing[i].body], solverBodies[bouncing[i].body]);
            }
        };
        double before = 0, pressed = 0, mixed = 0, gained = 0;
        forEach([&](const EnergyMember& then, const Body& body, const SolverBody& solverBody) {
            const MotionState& began = stateBeforeSubstep[then.body];
            const Vec3 faster = solverBody.velocity - then.velocity, spun = solverBody.spin - then.spin;
            const Mat3 axes = mat3Of(body.turn);
            before += twiceMoving(body, began.turn, began.velocity, began.spin);
            pressed += body.mass * dot(then.velocity, then.velocity) + twiceTurning(body, axes, then.spin, then.spin);
            mixed += body.mass * dot(then.velocity, faster) + twiceTurning(body, axes, then.spin, spun);
            gained += body.mass * dot(faster, faster) + twiceTurning(body, axes, spun, spun);
        });
        const double root = mixed * mixed - gained * (pressed - before);
        const double share = gained > 0 ? std::clamp((std::sqrt(std::max(root, 0.0)) - mixed) / gained, 0.0, 1.0) : 0;
        double mass = 0, along = 0, turning = 0;
        Vec3 momentum;
        forEach([&](const EnergyMember& then, const Body& body, SolverBody& solverBody) {
            solverBody.velocity = then.velocity + (solverBody.velocity - then.velocity) * share;
            solverBody.spin = then.spin + (solverBody.spin - then.spin) * share;
            mass += body.mass;
            momentum = momentum + solverBody.velocity * body.mass;
            along += body.mass * dot(solverBody.velocity, solverBody.velocity);
            turning += twiceTurning(body, mat3Of(body.turn), solverBody.spin, solverBody.spin);
        });
        if (root >= 0 && share > 0) return;
        const Vec3 together = momentum * (1 / mass);
        const double shared = mass * dot(together, together), own = along + turning - shared;
        const double kept = own > 0 ? std::sqrt(std::clamp((before - shared) / own, 0.0, 1.0)) : 1;
        forEach([&](const EnergyMember&, const Body&, SolverBody& solverBody) {
            solverBody.velocity = together + (solverBody.velocity - together) * kept;
            solverBody.spin = solverBody.spin * kept;
        });
    };
    const auto keepEnergy = [&] {
        gains.assign(bouncing.size(), 0);
        for (const EnergyMember& each : bouncing) {
            if (bouncing[each.leader].getsEnergy) continue;
            const Body& body = bodies_[each.body];
            const SolverBody& solverBody = solverBodies[each.body];
            const MotionState& began = stateBeforeSubstep[each.body];
            const auto [least, most] = std::minmax({body.inertia.x, body.inertia.y, body.inertia.z});
            gains[each.leader] += body.mass * (dot(solverBody.velocity, solverBody.velocity) - dot(began.velocity, began.velocity)) +
                                  most * dot(solverBody.spin, solverBody.spin) - least * dot(began.spin, began.spin);
        }
        const bool mayGain = std::any_of(gains.begin(), gains.end(), [](double gain) { return gain > 0; });
        if (!mayGain) return;
        for (double& gain : gains) gain = gain > 0 ? 0 : -INFINITY;
        for (const EnergyMember& each : bouncing) {
            if (bouncing[each.leader].getsEnergy || gains[each.leader] == -INFINITY) continue;
            const Body& body = bodies_[each.body];
            const SolverBody& solverBody = solverBodies[each.body];
            const MotionState& began = stateBeforeSubstep[each.body];
            gains[each.leader] += twiceMoving(body, body.turn, solverBody.velocity, solverBody.spin) - twiceMoving(body, began.turn, began.velocity, began.spin);
        }
        for (size_t first = 0; first < bouncing.size(); ++first) {
            if (gains[first] > 0) keepEnergyOf(first);
        }
    };

    const auto keepEnergyOnHinges = [&] {
        strong.clear();
        for (const BodyPairContacts& group : groups) {
            if (isPressing(group)) strong.push_back(&group);
        }
        groupByEnergy(strong, true, solverBodies, places, bouncing);
        for (Linkage& linkage : linkages) {
            const bool isFree = !linkage.isDriven() && places[firstBodyOf(linkage)] < 0;
            if (isFree && (linkage.energyGained() > 0 || !linkage.isAtEndStop())) linkage.removeEnergy(linkage.energyGained(), false);
        }
        for (size_t first = 0; first < bouncing.size(); ++first) {
            if (bouncing[first].getsEnergy || bouncing[first].leader != static_cast<int>(first)) continue;
            double gained = 0, mass = 0;
            Vec3 momentum;
            bool isHung = false;
            int things = 0;
            Linkage* row = nullptr;
            const auto forEach = [&](auto&& act) {
                for (size_t i = first; i < bouncing.size(); ++i) {
                    if (bouncing[i].leader == static_cast<int>(first)) act(bouncing[i].body, solverBodies[bouncing[i].body]);
                }
            };
            const auto forEachBody = [&](auto&& act) {
                forEach([&](int body, SolverBody& solverBody) {
                    if (!solverBody.linkage) return act(bodies_[body], solverBody);
                    for (int link = solverBody.linkage->firstLinkWithBody(); link < solverBody.linkage->count(); ++link) {
                        SolverBody& each = solverBodies[solverBody.linkage->bodyOf(link)];
                        each.readVelocity();
                        act(bodies_[solverBody.linkage->bodyOf(link)], each);
                    }
                });
            };
            forEach([&](int body, SolverBody& solverBody) {
                ++things;
                if (solverBody.linkage) {
                    row = solverBody.linkage;
                    isHung |= !row->isLoose();
                    gained += row->energyGained();
                } else {
                    const MotionState& began = stateBeforeSubstep[body];
                    gained += (twiceMoving(bodies_[body], bodies_[body].turn, solverBody.velocity, solverBody.spin) -
                               twiceMoving(bodies_[body], began.turn, began.velocity, began.spin)) / 2;
                }
            });
            if (!row || gained <= 0) continue;
            if (things == 1) {
                row->removeEnergy(gained, row->isPushedFromOutside());
                continue;
            }
            forEachBody([&](const Body& body, const SolverBody& solverBody) { mass += body.mass, momentum = momentum + solverBody.velocity * body.mass; });
            const Vec3 together = isHung ? Vec3{} : momentum * (1 / mass);
            double twice = 0;
            forEachBody([&](const Body& body, const SolverBody& solverBody) { twice += twiceMoving(body, body.turn, solverBody.velocity - together, solverBody.spin); });
            const double kept = twice > 0 ? std::sqrt(std::max(1 - 2 * gained / twice, 0.0)) : 1;
            forEach([&](int, SolverBody& solverBody) {
                if (solverBody.linkage) return solverBody.linkage->scaleSpeeds(kept, together);
                solverBody.velocity = together + (solverBody.velocity - together) * kept;
                solverBody.spin = solverBody.spin * kept;
            });
        }
    };

    const bool hasUndriven = std::any_of(linkages.begin(), linkages.end(), [](const Linkage& linkage) { return !linkage.isDriven(); });
    const int firstSubstep = substep;
    bool isSearchDue = false;
    for (; !isSearchDue && substep < kSubsteps; ++substep) {
        for (SolverBody& solverBody : solverBodies) {
            limitSpinAboutLength(solverBody);
            solverBody.isPushed = false;
            if (solverBody.isFree && !solverBody.linkage) solverBody.velocity = solverBody.velocity + settings_.gravity * kSubstepSeconds;
        }
        updateSupplyVolts();
        for (size_t i = 0; i < solverBodies.size(); ++i) {
            const SolverBody& solverBody = solverBodies[i];
            isFast[i] = false;
            if (!solverBody.isFree || !solverBody.isNearSomething || solverBody.linkage) continue;
            stateBeforeSubstep[i] = {solverBody.velocity, solverBody.spin, bodies_[i].turn};
            isFast[i] = dot(solverBody.spin, solverBody.spin) * kSubstepSeconds * kSubstepSeconds > kFastTurnRadians * kFastTurnRadians;
        }
        settle([](Linkage& linkage) { return linkage.begin(), true; });
        for (SolverContact& contact : solverContacts) {
            if (!contact.mayBounce) continue;
            solverBodies[contact.bodyA].readApproachVelocity();
            solverBodies[contact.bodyB].readApproachVelocity();
            for (int i = 0; i < contact.rowCount; ++i) {
                ContactRow& row = rows[contact.firstRow + i];
                row.approachSpeed = contact.separationSpeed(row, solverBodies[contact.bodyA], solverBodies[contact.bodyB]);
            }
        }
        for (SolverContact& contact : solverContacts) {
            SolverBody& a = solverBodies[contact.bodyA];
            SolverBody& b = solverBodies[contact.bodyB];
            a.applyAngularImpulse(contact.rollingImpulse * -1, b);
            b.applyAngularImpulse(contact.rollingImpulse, a);
            for (int i = 0; i < contact.rowCount; ++i) {
                const ContactRow& row = rows[contact.firstRow + i];
                const Vec3 total =
                    contact.normal * row.normalImpulse + contact.tangent1 * row.frictionImpulse1 + contact.tangent2 * row.frictionImpulse2;
                a.applyImpulseAt(total, row.armA, -1, b);
                b.applyImpulseAt(total, row.armB, 1, a);
            }
        }
        settle([](Linkage& linkage) { return linkage.updateSaturatedMotors(); });
        const double substepStart = substep * kSubstepSeconds;
        // One that is squeezed is what makes this worth its time. Then all that disagree are solved again, not only what
        // touches that one: it is squeezed by what others push onto it.
        const auto solveUntilAllAreSolved = [&](bool separatesOverlaps) {
            bool isAnyUnsolved = std::any_of(groups.begin(), groups.end(), [&](const BodyPairContacts& group) {
                const bool isUneven = isSqueezed[group.first->bodyA] || isSqueezed[group.first->bodyB];
                return isUneven && !group.isHinged() && isUnsolved(group);
            });
            if (!isAnyUnsolved) return;
            for (BodyPairContacts& group : groups) group.pushCountWhenSolvedA = group.pushCountWhenSolvedB = -1;
            for (int round = 1; isAnyUnsolved && round < kMaxRoundsUntilSolved; ++round) {
                isAnyUnsolved = false;
                for (BodyPairContacts& group : groups) {
                    if (!stillNeedsSolving(group)) continue;
                    solve(group, spring, separatesOverlaps, substepStart);
                    isAnyUnsolved = true;
                }
                for (Linkage& linkage : linkages) linkage.applyEndStopsAndFriction();
            }
        };
        for (const BodyPairContacts& group : groups) solve(group, spring, true, substepStart);
        solveUntilAllAreSolved(true);
        for (Linkage& linkage : linkages) {
            linkage.applyEndStopsAndFriction();
            bool isPushed = false;
            for (int link = linkage.firstLinkWithBody(); link < linkage.count(); ++link) {
                isPushed |= solverBodies[linkage.bodyOf(link)].isPushed;
            }
            linkage.move(isPushed);
            for (int link = linkage.firstLinkWithBody(); link < linkage.count(); ++link) {
                Body& body = bodies_[linkage.bodyOf(link)];
                SolverBody& solverBody = solverBodies[linkage.bodyOf(link)];
                const Pose there = linkage.pose(link);
                solverBody.movedSinceSearch = solverBody.movedSinceSearch + there.position - body.position;
                solverBody.turnedSinceSearch = solverBody.turnedSinceSearch + wayBetween(body.turn, there.turn);
                body.position = there.position;
                body.turn = there.turn;
            }
        }
        for (size_t i = 0; i < solverBodies.size(); ++i) {
            SolverBody& solverBody = solverBodies[i];
            Body& body = bodies_[i];
            if ((!solverBody.isFree && body.motion != Motion::OnPath) || solverBody.linkage) continue;
            Vec3 moved = solverBody.velocity * kSubstepSeconds;
            // The speed at the end of the part is a little more than on the way, for a thing that falls freely.
            const bool fallsFreely = solverBody.isFree && !solverBody.isPushed;
            if (fallsFreely) moved = moved - settings_.gravity * (kSubstepSeconds * kSubstepSeconds / 2);
            solverBody.movedSinceSearch = solverBody.movedSinceSearch + moved;
            body.position = body.position + moved;
            if (solverBody.isFree && !body.hasUniformInertia && dot(solverBody.spin, solverBody.spin) > 1e-4) {
                const Vec3 angularMomentum = tensorInRoom(mat3Of(body.turn), body.inertia) * solverBody.spin;
                const Quat turned = rotatedWithoutTorque(body.turn, angularMomentum, body.inverseInertia, kSubstepSeconds);
                solverBody.turnedSinceSearch = solverBody.turnedSinceSearch + wayBetween(body.turn, turned);
                body.turn = turned;
                solverBody.spin = tensorInRoom(mat3Of(body.turn), body.inverseInertia) * angularMomentum;
            } else {
                solverBody.turnedSinceSearch = solverBody.turnedSinceSearch + solverBody.spin * kSubstepSeconds;
                body.turn = normalized(turnAlong(solverBody.spin * kSubstepSeconds) * body.turn);
            }
            if (!solverBody.isSlender) continue;
            const Mat3 turn = mat3Of(body.turn);
            solverBody.inverseInertia = tensorInRoom(turn, body.inverseInertia);
            const Vec3 across = cross(solverBody.longAxisAtSearch, solverBody.longAxis = turn * body.longAxis);
            solverBody.swungSinceSearch = mat3Of(normalized({1 + dot(solverBody.longAxisAtSearch, solverBody.longAxis), across.x, across.y, across.z}));
        }
        // A long thin body spins about its length for next to nothing. With the arms and axes from the start of the step
        // a push across it would seem to do that a little too, and soon it would spin like mad.
        for (SolverContact& contact : solverContacts) {
            if (solverBodies[contact.bodyA].isSlender || solverBodies[contact.bodyB].isSlender) {
                prepare(contact, &rows[contact.firstRow], solverBodies[contact.bodyA], solverBodies[contact.bodyB]);
            }
        }
        settle([](Linkage& linkage) { return linkage.updateSaturatedMotors(); });
        for (int round = 0; round < kRelaxationRounds; ++round) {
            for (const BodyPairContacts& group : groups) solve(group, spring, false, substepStart);
            for (Linkage& linkage : linkages) linkage.applyEndStopsAndFriction();
        }
        solveUntilAllAreSolved(false);

        hits.clear();
        strong.clear();
        for (const BodyPairContacts& group : groups) {
            if (isHit(group)) {
                hits.push_back(&group);
                continue;
            }
            if (!isFast[group.first->bodyA] && !isFast[group.first->bodyB]) continue;
            if ((group.a.isPushed && group.b.isPushed) || isPressing(group)) strong.push_back(&group);
        }
        strong.insert(strong.begin(), hits.begin(), hits.end());
        groupByEnergy(strong, false, solverBodies, places, bouncing);
        const int kBounceRounds = 8;
        bool changes = true;
        for (int round = 0; changes && round < kBounceRounds; ++round) {
            changes = false;
            for (const BodyPairContacts* group : hits) changes |= bounce(*group);
            for (Linkage& linkage : linkages) linkage.applyEndStopsAndFriction();
        }
        keepEnergy();
        for (Linkage& linkage : linkages) linkage.end(!hits.empty());
        if (hasUndriven) keepEnergyOnHinges();
        // A blow is over at once and must not be there again in the next part.
        for (const BodyPairContacts* group : hits) {
            if (isHeld[group->first->bodyA] || isHeld[group->first->bodyB]) continue;
            for (const SolverContact& contact : *group) {
                for (int i = 0; i < contact.rowCount; ++i) {
                    ContactRow& row = rows[contact.firstRow + i];
                    if (isHit(row)) row.normalImpulse = row.frictionImpulse1 = row.frictionImpulse2 = 0;
                }
            }
        }

        // The points where something touches move as if on a straight line. On a circle they are off it by half the angle's
        // square, times the radius. Before that shows, in the next part, another corner may be the lowest.
        const double kToleratedArcShareOfAllowedDepth = 0.1;  // Of the allowed depth.
        for (size_t i = 0; i < bodies_.size(); ++i) {
            const SolverBody& solverBody = solverBodies[i];
            if (!solverBody.isFree || !solverBody.isNearSomething || solverBody.linkage || bodies_[i].hasUniformInertia) continue;
            const double turning = length(solverBody.spin) * kSubstepSeconds;
            searches[i].turnedRadians += turning;
            const double angle = searches[i].turnedRadians + turning;
            const double arcHeight = bodies_[i].reach * angle * angle / 2;
            searches[i].isDue = arcHeight > kToleratedArcShareOfAllowedDepth * allowedDepth(bodies_[i].smallestSide);
            isSearchDue |= searches[i].isDue;
        }
    }
    if (isSearchDue) {
        for (size_t i = 0; i < bodies_.size(); ++i) {
            // How far a long thin one has swung is only known since here.
            searches[i].isDue = searches[i].isDue || solverBodies[i].isSlender;
            searches[i].maxTravel += length(solverBodies[i].movedSinceSearch) + length(solverBodies[i].turnedSinceSearch) * bodies_[i].reach;
        }
    }

    for (size_t i = 0; i < bodies_.size(); ++i) {
        if (!solverBodies[i].isFree) continue;
        solverBodies[i].readVelocity();
        limitSpinAboutLength(solverBodies[i]);
        bodies_[i].velocity = solverBodies[i].velocity;
        bodies_[i].spin = solverBodies[i].spin;
    }
    for (const SolverContact& contact : solverContacts) {
        Contact& stored = contacts_[contact.contactIndex];
        stored.rollingImpulse = contact.rollingImpulse;
        bool isNear = false;
        for (int k = 0; k < contact.rowCount; ++k) {
            const ContactRow& row = rows[contact.firstRow + k];
            TouchPoint& push = stored.points[k];
            push.gap = contact.gapNow(row, solverBodies[contact.bodyA], solverBodies[contact.bodyB]);
            push.normalImpulse = row.normalImpulse;
            push.frictionImpulse = contact.tangent1 * row.frictionImpulse1 + contact.tangent2 * row.frictionImpulse2;
            isNear |= push.gap <= touchingGap(*pieces_[stored.pieceA].shape, *pieces_[stored.pieceB].shape);
        }
        stored.presses = contact.pressedAfterSeconds >= 0 || (firstSubstep > 0 && stored.presses);
        stored.touches = stored.presses || isNear;
        if (!stored.touches) stored.sinceSeconds = -1;
        if (stored.presses && stored.sinceSeconds < 0) stored.sinceSeconds = seconds() + contact.pressedAfterSeconds;
    }
    return substep;
}

// A thing that bounced or was pushed in this step may be past something that was not in its way before.
void World::stopWhatPassedThrough(std::vector<NearPair>& pairs, const std::vector<double>& expectedTravels) {
    // How each body went in this step, as if steadily.
    struct Travel {
        Mat3 turnBefore;
        Vec3 moved, turned;
    };
    const auto travelOf = [&](const Body& body) {
        return Travel{mat3Of(body.turnBefore), body.position - body.positionBefore, wayBetween(body.turnBefore, body.turn)};
    };
    std::vector<Travel> travels;
    travels.reserve(bodies_.size());
    // No point of a body went farther than this.
    std::vector<double> travelMetres(bodies_.size());
    for (size_t i = 0; i < bodies_.size(); ++i) {
        const Body& body = bodies_[i];
        travels.push_back(travelOf(body));
        if (isMoving(body)) travelMetres[i] = length(travels[i].moved) + length(travels[i].turned) * body.reach;
    }
    const auto canBeStopped = [&](int body) { return bodies_[body].motion == Motion::Free && !isInTree(bodies_[body]); };
    // One that was hit may meet things that were not even near it as the step began.
    std::vector<bool> wentTooFar(bodies_.size());
    bool didAnyGoTooFar = false;
    for (size_t i = 0; i < bodies_.size(); ++i) {
        wentTooFar[i] = canBeStopped(static_cast<int>(i)) && travelMetres[i] > std::max(expectedTravels[i], allowedDepth(bodies_[i].smallestSide));
        didAnyGoTooFar |= wentTooFar[i];
    }
    if (didAnyGoTooFar) {
        const auto comesFirst = [](const NearPair& a, const NearPair& b) { return a.pair < b.pair; };
        const auto count = static_cast<long>(pairs.size());
        for (const NearPair& near : pairsThatAreNear(movingPieces())) {
            if (!wentTooFar[pieces_[near.pair >> 32].body] && !wentTooFar[pieces_[near.pair & 0xffffffffu].body]) continue;
            if (!std::binary_search(pairs.begin(), pairs.begin() + count, near, comesFirst)) pairs.push_back(near);
        }
        std::inplace_merge(pairs.begin(), pairs.begin() + count, pairs.end(), comesFirst);
    }
    const auto isRewindableTree = [&](int body) {
        if (!isInTree(bodies_[body])) return false;
        const int tree = treeOf(body);
        return bodies_[tree].motion != Motion::OnPath && std::none_of(hinges_.begin(), hinges_.end(), [&](const Hinge& hinge) {
            return hinge.isOnPath && treeOf(hinge.body) == tree;
        });
    };
    const auto rewindTree = [&](int tree, double share, bool isStuck) {
        Body& base = bodies_[tree];
        std::vector<int> treeHinges;
        for (int i = 0; i < hingeCount(); ++i) {
            if (treeOf(hinges_[i].body) == tree) treeHinges.push_back(i);
        }
        std::vector<double> energyBefore;
        for (const Linkage& linkage : linkagesOf(treeHinges)) energyBefore.push_back(linkage.isDriven() ? 0 : linkage.energy());
        if (base.motion == Motion::Free) {
            const Pose rewound = between({base.positionBefore, base.turnBefore}, {base.position, base.turn}, share);
            base.position = rewound.position;
            base.turn = rewound.turn;
            travels[tree] = travelOf(base);
        }
        for (int i : treeHinges) {
            hinges_[i].angle = hinges_[i].angleBefore + (hinges_[i].angle - hinges_[i].angleBefore) * share;
            if (isStuck) hinges_[i].speed *= share;
        }
        std::vector<Linkage> linkages = linkagesOf(treeHinges);
        for (size_t i = 0; i < linkages.size(); ++i) {
            const double gained = linkages[i].isDriven() ? 0 : linkages[i].energy() - energyBefore[i];
            if (gained <= 0) continue;
            linkages[i].removeEnergy(gained, true);
            if (!linkages[i].isLoose()) continue;
            const Twist twist = linkages[i].twist(linkages[i].firstLinkWithBody());
            base.velocity = twist.velocity;
            base.spin = twist.spin;
        }
        std::vector<Pose> before;
        for (int hinge : treeHinges) before.push_back({bodies_[hinges_[hinge].body].positionBefore, bodies_[hinges_[hinge].body].turnBefore});
        placeOnHinges(treeHinges);
        for (size_t i = 0; i < treeHinges.size(); ++i) {
            Body& body = bodies_[hinges_[treeHinges[i]].body];
            body.positionBefore = before[i].position;
            body.turnBefore = before[i].turn;
            travels[&body - bodies_.data()] = travelOf(body);
        }
    };
    const auto wentFarEnoughToCheck = [&](int body, bool isKnown, bool mayRewindTree) {
        const double smallestSide = bodies_[body].smallestSide;
        return (canBeStopped(body) || (mayRewindTree && isRewindableTree(body))) && travelMetres[body] > (isKnown ? 0.2 * smallestSide : allowedDepth(smallestSide));
    };
    const auto motionOf = [&](const PlacedPiece& piece) {
        const Vec3 before = bodies_[piece.body].positionBefore;
        const auto& [turn, moved, turned] = travels[piece.body];
        return Moving{{piece.shape.get(), before + turn * piece.position, turn * piece.turn}, before,
                      moved * kStepsPerSecond, turned * kStepsPerSecond};
    };
    const auto mayHavePassed = [&](const PlacedPiece& pieceA, const PlacedPiece& pieceB) {
        const double least = std::min(pieceA.shape->smallestSide, pieceB.shape->smallestSide);
        if (travelMetres[pieceA.body] + travelMetres[pieceB.body] <= least) return false;
        double distance = 0;
        for (int number : {pieceA.body, pieceB.body}) {
            const Body& body = bodies_[number];
            const Vec3 turned = travels[number].turned;
            const double about = isSlender(body) ? dot(turned, travels[number].turnBefore * body.longAxis) : 0;
            distance += length(travels[number].moved) + std::sqrt(std::max(dot(turned, turned) - about * about, 0.0)) * body.reach;
        }
        return distance > least;
    };
    for (const auto& [pair, gap, waysThen, hasParted, partedAlong] : pairs) {
        const PlacedPiece& pieceA = pieces_[pair >> 32];
        const PlacedPiece& pieceB = pieces_[pair & 0xffffffffu];
        const double travel = travelMetres[pieceA.body] + travelMetres[pieceB.body];
        if (gap - waysThen > travel || (gap > travel && !mayHavePassed(pieceA, pieceB))) continue;
        Body& bodyA = bodies_[pieceA.body];
        Body& bodyB = bodies_[pieceB.body];
        const auto known = std::lower_bound(contacts_.begin(), contacts_.end(), pair,
                                            [](const Contact& contact, uint64_t wanted) { return contact.pair < wanted; });
        const bool isKnown = known != contacts_.end() && known->pair == pair;
        const bool mayRewindTree = !isInTree(bodyA) || !isInTree(bodyB);
        if (!wentFarEnoughToCheck(pieceA.body, isKnown, mayRewindTree) && !wentFarEnoughToCheck(pieceB.body, isKnown, mayRewindTree)) continue;
        const Moving a = motionOf(pieceA), b = motionOf(pieceB);
        std::optional<double> time;
        if (!isKnown && !hasParted) {
            time = timeUntilNearer(a, b, -touchingGap(*pieceA.shape, *pieceB.shape), kStepSeconds, nullptr);
        } else if (mayRewindTree && (!isLed(bodyA) || isRewindableTree(pieceA.body)) && (!isLed(bodyB) || isRewindableTree(pieceB.body))) {
            const int kMaxInterruptedSteps = 8;  // In a row, or it could hang there for ever.
            const Vec3 along = isKnown ? known->normal : partedAlong;
            const double depth = allowedDepth(std::min(pieceA.shape->smallestSide, pieceB.shape->smallestSide));
            const bool endsApart = gapAlong(moving(pieceA).placed, moving(pieceB).placed, along) > -depth;
            if (isKnown && !endsApart && known->interruptedSteps < kMaxInterruptedSteps) time = timeUntilDeep(a, b, along);
            if (isKnown) known->interruptedSteps = time ? known->interruptedSteps + 1 : 0;
            if (!time && mayHavePassed(pieceA, pieceB) && !(endsApart && gapAlong(a.placed, b.placed, along) > -depth)) {
                time = timeUntilPassing(a, b);
            }
        }
        if (!time) continue;
        for (int body : {pieceA.body, pieceB.body}) {
            if (mayRewindTree && isRewindableTree(body)) rewindTree(treeOf(body), *time * kStepsPerSecond, isKnown && known->interruptedSteps > 1);
        }
        for (Body* body : {&bodyA, &bodyB}) {
            if (body->motion != Motion::Free || body->isAsleep || isInTree(*body)) continue;
            const Pose there = between({body->positionBefore, body->turnBefore}, {body->position, body->turn},
                                       *time * kStepsPerSecond);
            // The spin turns back with it. A rod that spins fast about its length would else begin to tumble.
            body->spin = mat3Of(there.turn * opposite(body->turn)) * body->spin;
            body->velocity = body->velocity - settings_.gravity * (kStepSeconds - *time);
            body->position = there.position;
            body->turn = there.turn;
            travels[body - bodies_.data()] = travelOf(*body);
        }
    }
}

void World::putStillThingsToSleep() {
    const std::vector<int> leaderOfGroup = touchingGroups();
    std::vector<double> stillSecondsOfGroup(bodies_.size(), 1e300);
    for (int i = 0; i < bodyCount(); ++i) {
        Body& body = bodies_[i];
        if (body.motion != Motion::Free) continue;
        const double fastest = length(body.velocity) + length(body.spin) * body.reach;
        body.stillSeconds = fastest < kStillSpeed ? body.stillSeconds + kStepSeconds : 0;
        stillSecondsOfGroup[leaderOfGroup[i]] = std::min(stillSecondsOfGroup[leaderOfGroup[i]], body.stillSeconds);
    }
    for (int i = 0; i < bodyCount(); ++i) {
        Body& body = bodies_[i];
        if (body.motion != Motion::Free || body.isAsleep || stillSecondsOfGroup[leaderOfGroup[i]] < kStillSecondsUntilAsleep) continue;
        body.isAsleep = true;
        body.velocity = body.spin = {};
        if (body.hinge >= 0) hinges_[body.hinge].speed = 0;
    }
}

void Playback::advance(double seconds, const std::function<void(World&)>& beforeStep) {
    const double kRoundingInSteps = 1e-6;  // Of a step. Sums of frame times are never exact.
    shownShareOfStep_ += seconds * World::kStepsPerSecond;
    while (shownShareOfStep_ > 1 + kRoundingInSteps) {
        if (beforeStep) beforeStep(world_);
        world_.step();
        shownShareOfStep_ -= 1;
    }
    if (shownShareOfStep_ > 1 - kRoundingInSteps) shownShareOfStep_ = 1;
}

Pose Playback::shownPose(int body) const {
    return between(world_.poseBefore(body), world_.pose(body), shownShareOfStep_);
}

double Playback::shownAngle(int hinge) const {
    const double before = world_.angleBefore(hinge);
    return before + (world_.angle(hinge) - before) * shownShareOfStep_;
}

}
