#include "world.h"

#include <algorithm>
#include <map>
#include <numeric>

namespace physics {

namespace {

// Each step is solved in this many parts, one after the other. The touching points stay the same, unless something spins fast.
const int kParts = 4;
const double kPartSeconds = World::kStepSeconds / kParts;

// How things that are inside each other get apart: like on a stiff spring that is damped so much that it never swings.
// If it is much softer, a tall stack of small things buckles on it. If it is stiffer, a stack never quite comes to rest.
const double kSpringHertz = 210;
const double kSpringDamping = 20;
const double kFastestWayOut = 0.2;  // m/s
const double kTangledMetres = 0.002;  // Arms that are less deep in each other than this are pushed apart.
// Newtons at one point, from an arm on its path against hinges on something that stands still, and from its jaw. What cannot get out of
// the way, as a door along its hinge or a thing between the jaw and the ground, would else be pressed twice as hard in each step until
// it flew off. So the arm goes in.
const double kMostOfAnArm = 100;
const double kWedgedMetres = 0.0001;
const double kMostOfWedged = 50;
const double kLeadingOut = 20;
const double kTrialSeconds = 1.5;
const double kCalm = 0.005;
const int kFastSteps = 3;
const int kCalmSteps = 24;
const double kThingThrown = 1.1;
const double kThrown = 0.5;
const int kQuietRounds = 2;         // With one alone a stack that stands askew goes on swaying.

// Radians per second about its length, for something long and thin that is not round, while it is near something. The least
// push on its edge spins it so fast that its sides go by several times in one step, and then no step finds the right one.
const double kFastestTwist = 80;

const double kSlowestBounce = 0.05;  // m/s. Slower than that a thing stays down.
const double kFarTurn = 0.05;
const double kFarthestTurn = 0.1;
const double kFineBounce = 0.001;    // m/s. A hit that is worked out to this is done.

// A light thing between heavy ones is pushed to and fro, and it takes many rounds until all pushes on it agree. With one alone
// it is pressed deep into what lies under it. What is no more than this many times as heavy counts as alike.
const double kAlikeMasses = 1.5;
const double kFineRound = 0.03;  // Of the allowed depth. Pushes that let nothing sink deeper than this in one part agree.
const int kMostRounds = 16;
const int kMostStops = 4;
const double kAgreed = 1e-6;
const int kAgreeing = 2;
const double kLeastOwn = 1e-9;
const double kAsOne = 0.7;
const int kFace = 3;
const double kSurelyFar = 1.01;  // More than the search for the nearest points is ever off.
const double kCorner = std::sqrt(3) - 1;  // A real corner sticks out of a rounded one by this share of the margin.
const double kStillSpeed = 0.003;    // m/s, of the fastest point.
const double kStillSecondsUntilAsleep = 0.5;

struct Spring {
    double speedPerMetre, share, give;
};

Spring springInParts() {
    const double turning = 2 * M_PI * kSpringHertz;
    const double damping = 2 * kSpringDamping + kPartSeconds * turning;
    const double stiffness = kPartSeconds * turning * damping;
    return {turning / damping, stiffness / (1 + stiffness), 1 / (1 + stiffness)};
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
    return isOnRoundSide(placed, normal) ? (half.x + half.y) / 2 : 0;
}

bool rollsUnevenly(const Shape& shape) {
    if (shape.kind == Shape::Kind::Ball) return !shape.isRoundBall();
    return shape.kind == Shape::Kind::Cylinder && shape.half.x != shape.half.y;
}

uint64_t pairOf(int pieceA, int pieceB) {
    return static_cast<uint64_t>(std::min(pieceA, pieceB)) << 32 | static_cast<uint64_t>(std::max(pieceA, pieceB));
}

// A symmetric matrix times a vector goes row by row as well.
Mat3 inRoom(const Mat3& turn, Vec3 alongAxes) { return scaledColumns(turn, alongAxes) * transposed(turn); }

Mat3 inverseOf(const Mat3& m) {
    const Vec3 a = cross(m.y, m.z), b = cross(m.z, m.x), c = cross(m.x, m.y);
    const double determinant = dot(m.x, a);
    if (!(determinant > 0)) return {{}, {}, {}};
    return transposed({a * (1 / determinant), b * (1 / determinant), c * (1 / determinant)});
}

// How a thing turns that nothing holds. Its angular momentum stays as it is in the room. As if two of its main inertias
// were alike, it turns about that and about its third axis, both evenly, which is exact. What is left turns it a little
// about one of the two as well, half of it before and half of it after.
Quat turnedFreely(const Quat& turn, Vec3 angularMomentum, Vec3 inverseInertia, double seconds) {
    const double inverse[3]{inverseInertia.x, inverseInertia.y, inverseInertia.z};
    int third = 0;
    double least = 1e300;
    for (int i = 0; i < 3; ++i) {
        const double unlike = std::fabs(inverse[(i + 1) % 3] - inverse[(i + 2) % 3]);
        if (unlike < least) {
            least = unlike;
            third = i;
        }
    }
    const int first = (third + 1) % 3, second = (third + 2) % 3;
    Quat now = turn;
    const auto turnAbout = [&](int axis, double time) {
        const Vec3 own = intoAxesOf(mat3Of(now), angularMomentum);
        const double angle = (axis == 0 ? own.x : axis == 1 ? own.y : own.z) * (inverse[axis] - inverse[first]) * time;
        now = now * turnAlong({axis == 0 ? angle : 0, axis == 1 ? angle : 0, axis == 2 ? angle : 0});
    };
    const double perSecond = inverse[third] - inverse[first];
    const double farthest = dot(angularMomentum, angularMomentum) * perSecond * perSecond * seconds * seconds;
    const bool isFar = least > 0 && farthest > kFarthestTurn * kFarthestTurn;
    const int times = isFar ? static_cast<int>(std::min(std::ceil(std::sqrt(farthest) / kFarthestTurn), 100.0)) : 1;
    const double each = isFar ? seconds / times : seconds;
    for (int i = 0; i < times; ++i) {
        if (least > 0) turnAbout(second, each / 2);
        turnAbout(third, each);
        if (least > 0) turnAbout(second, each / 2);
    }
    return normalized(turnAlong(angularMomentum * (inverse[first] * seconds)) * now);
}

// A body while a step is worked out.
struct Mover {
    Vec3 velocity, spin;
    double inverseMass = 0;
    Mat3 inverseInertia{{}, {}, {}};
    Vec3 moved, turned;  // Since its touching points were last looked for.
    bool isFree = false, isPushed = false;
    // Only for one that is long and thin: which way it points now, and how it came to since that look, without what it
    // turned about its length. A rod that rolls touches the floor below it all the time, not at a point that goes round.
    bool isSlender = false, isRound = false, isNear = false;  // Near something that it may touch.
    Vec3 along, alongAtFirst;
    Mat3 swung;
    // Only for one that hangs on a hinge. What pushes it moves all others too, so its speeds are asked for before each use.
    Linkage* linkage = nullptr;
    int link = 0;
    int timesPushed = 0;  // Only for one that hangs on none.

    Vec3 velocityAt(Vec3 arm) const { return velocity + cross(spin, arm); }
    Vec3 swing() const { return isSlender ? turned - along * dot(turned, along) : Vec3{}; }
    void refresh() {
        if (!linkage) return;
        const Twist twist = linkage->twist(link);
        velocity = twist.velocity;
        spin = twist.spin;
    }
    void showApproach() {
        if (!linkage) return;
        const Twist twist = linkage->approach(link);
        velocity = twist.velocity;
        spin = twist.spin;
    }
    // At its centre of mass, and about it.
    void pushAndTurn(Vec3 newtonSeconds, Vec3 newtonMetreSeconds, const Mover& by) {
        if (linkage) return linkage->push(link, newtonSeconds, newtonMetreSeconds, by.linkage == linkage), refresh();
        velocity = velocity + newtonSeconds * inverseMass;
        spin = spin + inverseInertia * newtonMetreSeconds;
        timesPushed += isFree;
    }
    void turnBy(Vec3 newtonMetreSeconds, const Mover& by) { pushAndTurn({}, newtonMetreSeconds, by); }
    void push(Vec3 newtonSeconds, Vec3 arm, double sign, const Mover& by) {
        pushAndTurn(newtonSeconds * sign, cross(arm, newtonSeconds) * sign, by);
    }
};

void limitTwist(Mover& mover) {
    if (!mover.isSlender || mover.isRound || !mover.isNear) return;
    const double twist = dot(mover.spin, mover.along);
    mover.spin = mover.spin + mover.along * (std::clamp(twist, -kFastestTwist, kFastestTwist) - twist);
}

// What each round of the solver reads comes first, as it then is in as few lines of the processor's memory as can be.
struct Row {
    Vec3 turnA, turnB;    // What a push along the normal turns: the arm times the normal.
    double gapAtStart = 0;
    // While its touch is worked out: how fast the point should open, and what friction would add.
    double opening = 0, share = 1, give = 0;
    double pushed = 0, rubbed1 = 0, rubbed2 = 0;
    double by1 = 0, by2 = 0;
    bool counts = true;  // Or else its push stays as it is.
    double normalMass = 0;
    Vec3 armA, armB;
    double coupling[ContactPoints::kMost]{};  // How much faster each point of the joint opens for a push at this one.
    double rubbing11 = 0, rubbing12 = 0, rubbing22 = 0;
    double rubbingLeast = 0;
    Vec3 spunA, spunB;    // The spin that a push along the normal gives, for each newton second.
    double approach = 0;
    Vec3 firstArmA, firstArmB;  // As the step began.
    double firstGap = 0;
};

// Two shapes that touch or are about to.
struct Joint {
    Vec3 normal;
    int first = 0, count = 0;
    double friction = 0, rollingLever = 0;
    double pressesFrom = -1;  // Seconds since the step began.
    bool mayHit = false, isCalm = false;
    bool isLinked = false;  // One of the two hangs on a hinge.
    bool isPrepared = false;  // See prepareToPush.
    bool isOnEdge = false;
    int a = 0, b = 0, contact = 0;
    double mostPushed = INFINITY;  // Newton seconds in one part of a step, at each point.
    Vec3 across1, across2;
    double restitution = 0;
    Vec3 rolled;
    Mat3 rollingMass;

    double gapNow(const Row& row, const Mover& moverA, const Mover& moverB) const {
        return row.gapAtStart + dot(normal, moverB.moved - moverA.moved) + dot(row.turnB, moverB.turned) -
               dot(row.turnA, moverA.turned);
    }
    double openingSpeed(const Row& row, const Mover& moverA, const Mover& moverB) const {
        return dot(normal, moverB.velocity - moverA.velocity) + dot(row.turnB, moverB.spin) - dot(row.turnA, moverA.spin);
    }
};

// How two movers go faster for a push on b, and the same against a.
struct Gain {
    Twist a, b;

    Vec3 opening(Vec3 armA, Vec3 armB) const {
        return b.velocity + cross(b.spin, armB) - a.velocity - cross(a.spin, armA);
    }
};

Gain gainOf(const Mover& a, const Mover& b, Vec3 newtonSeconds, Vec3 turningA, Vec3 turningB) {
    const auto alone = [](const Mover& mover, Vec3 push, Vec3 turning) {
        if (!mover.linkage) return Twist{push * mover.inverseMass, mover.inverseInertia * turning};
        return mover.linkage->twistFor(mover.link, mover.linkage->speedsGained(mover.link, push, turning));
    };
    Gain gain{alone(a, newtonSeconds * -1, turningA * -1), alone(b, newtonSeconds, turningB)};
    if (!a.linkage || a.linkage != b.linkage) return gain;
    // What pushes one link moves the other.
    const Twist more = a.linkage->twistFor(a.link, a.linkage->speedsGained(b.link, newtonSeconds, turningB));
    const Twist less = b.linkage->twistFor(b.link, b.linkage->speedsGained(a.link, newtonSeconds * -1, turningA * -1));
    gain.a = {gain.a.velocity + more.velocity, gain.a.spin + more.spin};
    gain.b = {gain.b.velocity + less.velocity, gain.b.spin + less.spin};
    return gain;
}

// How fast a push must move something to count, for each newton second. A hinge does not give way along its axis.
const double kLeastGain = 1e-9;

void setRubbing(Row& row, double k11, double k12, double k22) {
    const double determinant = k11 * k22 - k12 * k12;
    row.rubbing11 = k22 / determinant;
    row.rubbing22 = k11 / determinant;
    row.rubbing12 = -k12 / determinant;
    row.rubbingLeast = 1 / ((k11 + k22) / 2 + std::hypot((k11 - k22) / 2, k12));
}

void setArms(Row& row, const Joint& joint, Vec3 armA, Vec3 armB) {
    row.armA = armA;
    row.armB = armB;
    row.turnA = cross(armA, joint.normal);
    row.turnB = cross(armB, joint.normal);
}

// How fast a push at this point alone moves two that hang on no hinge.
void setMasses(Row& row, const Joint& joint, const Mover& a, const Mover& b) {
    const Vec3 armA = row.armA, armB = row.armB;
    row.spunA = a.inverseInertia * row.turnA;
    row.spunB = b.inverseInertia * row.turnB;
    const double masses = a.inverseMass + b.inverseMass;
    row.normalMass = 1 / (masses + dot(row.turnA, row.spunA) + dot(row.turnB, row.spunB));
    const auto coupling = [&](Vec3 along, Vec3 other) {
        return dot(cross(armA, along), a.inverseInertia * cross(armA, other)) +
               dot(cross(armB, along), b.inverseInertia * cross(armB, other));
    };
    const double k11 = masses + coupling(joint.across1, joint.across1);
    const double k22 = masses + coupling(joint.across2, joint.across2);
    const double k12 = coupling(joint.across1, joint.across2);
    setRubbing(row, k11, k12, k22);
}

void prepareFree(Joint& joint, Row* rows, const Mover& a, const Mover& b) {
    for (int i = 0; i < joint.count; ++i) setMasses(rows[i], joint, a, b);
    for (int i = 0; i < joint.count; ++i) {
        Row& row = rows[i];
        for (int k = 0; k < joint.count; ++k) {
            row.coupling[k] = a.inverseMass + b.inverseMass + dot(row.turnA, rows[k].spunA) + dot(row.turnB, rows[k].spunB);
        }
    }
    if (joint.rollingLever > 0) {
        const Mat3 &ofA = a.inverseInertia, &ofB = b.inverseInertia;
        joint.rollingMass = inverseOf({ofA.x + ofB.x, ofA.y + ofB.y, ofA.z + ofB.z});
    }
}

// The same for a joint of which one side, or both, hang on hinges.
void prepareLinked(Joint& joint, Row* rows, const Mover& a, const Mover& b) {
    const auto along = [&](const Row& row, Vec3 way) { return gainOf(a, b, way, cross(row.armA, way), cross(row.armB, way)); };
    for (int i = 0; i < joint.count; ++i) {
        Row& row = rows[i];
        const Gain pressed = along(row, joint.normal);
        for (int k = 0; k < joint.count; ++k) {
            row.coupling[k] = dot(joint.normal, pressed.opening(rows[k].armA, rows[k].armB));
        }
        row.normalMass = row.coupling[i] > kLeastGain ? 1 / row.coupling[i] : 0;
        const Vec3 rubbed1 = along(row, joint.across1).opening(row.armA, row.armB);
        const Vec3 rubbed2 = along(row, joint.across2).opening(row.armA, row.armB);
        const double k11 = dot(joint.across1, rubbed1), k22 = dot(joint.across2, rubbed2);
        const double least = kLeastGain + 1e-6 * (k11 + k22);  // It may be able to go one way only.
        setRubbing(row, k11 + least, dot(joint.across1, rubbed2), k22 + least);
    }
    if (joint.rollingLever > 0) {
        Mat3 spun;
        for (Vec3* column : {&spun.x, &spun.y, &spun.z}) {
            const Gain gain = gainOf(a, b, {}, *column, *column);
            *column = gain.b.spin - gain.a.spin;
        }
        joint.rollingMass = inverseOf(spun);
    }
}

// How a push at each point would move the two. It takes long, and most of what is near never pushes. So it waits until something
// does.
void prepareToPush(Joint& joint, Row* rows, const Mover& a, const Mover& b) {
    if (joint.isPrepared) return;
    joint.isPrepared = true;
    (joint.isLinked ? prepareLinked : prepareFree)(joint, rows, a, b);
}

// What follows from the arms and from how the two bodies stand.
void prepare(Joint& joint, Row* rows, const Mover& a, const Mover& b) {
    for (int i = 0; i < joint.count; ++i) {
        Row& row = rows[i];
        if (a.isSlender || b.isSlender) {
            const Vec3 armA = a.swung * row.firstArmA, armB = b.swung * row.firstArmB;
            setArms(row, joint, armA, armB);
            row.gapAtStart = row.firstGap + dot(joint.normal, armB - row.firstArmB - armA + row.firstArmA) -
                             dot(row.turnB, b.swing()) + dot(row.turnA, a.swing());
        } else {
            setArms(row, joint, row.firstArmA, row.firstArmB);
            row.gapAtStart = row.firstGap;
        }
    }
    joint.isPrepared = false;
}

void resistRolling(Joint& joint, Row* rows, Mover& a, Mover& b) {
    double load = 0;
    int pressing = 0;
    for (int i = 0; i < joint.count; ++i) {
        load += rows[i].pushed;
        pressing += rows[i].pushed > 0;
    }
    if (joint.isOnEdge && pressing > 2) load = 0;  // It lies flat, and those points keep it from turning already.
    if (load == 0 && dot(joint.rolled, joint.rolled) == 0) return;
    if (load > 0) prepareToPush(joint, rows, a, b);
    Vec3 wanted = joint.rolled - joint.rollingMass * (b.spin - a.spin);
    const double most = joint.rollingLever * load, size = length(wanted);
    if (size > most) wanted = wanted * (most / size);
    const Vec3 change = wanted - joint.rolled;
    joint.rolled = wanted;
    a.turnBy(change * -1, b);
    b.turnBy(change, a);
    if (joint.isLinked) a.refresh();
}

// All that touches between the same two bodies, which can have several pieces each. It is worked out together. One after the
// other, the first would get more than their share of a hit, and what lands evenly would go off to the side or turn.
struct Group {
    Joint *first, *last;
    Row* rows;  // Of all joints.
    Mover &a, &b;
    double fine;  // m/s. Pushes that agree to this need no more rounds.
    int agreedA = -1, agreedB = -1;  // How often its two had been pushed when it was last found to agree.

    Joint* begin() const { return first; }
    Joint* end() const { return last; }
    bool isLinked() const { return first->isLinked; }
    int count() const { return static_cast<int>(last - first); }
    bool rubs() const {
        return std::any_of(first, last, [](const Joint& joint) { return joint.friction > 0; });
    }
};

// Pushes on b, and against a, that are summed up to be given at once.
struct Sum {
    Vec3 newtonSeconds, turningA, turningB;

    void add(const Row& row, Vec3 push) {
        newtonSeconds = newtonSeconds + push;
        turningA = turningA + cross(row.armA, push);
        turningB = turningB + cross(row.armB, push);
    }
    void give(const Group& group, double share) const {
        group.a.pushAndTurn(newtonSeconds * -share, turningA * -share, group.b);
        group.b.pushAndTurn(newtonSeconds * share, turningB * share, group.a);
        if (group.isLinked()) group.a.refresh();  // Both may be links of one arm.
    }
};

// Each point is asked, at the same moment as the others, what would stop it if it were alone. Of that each gets the same
// share, the one that stops them best together.
void rub(const Group& group) {
    const Mover &a = group.a, &b = group.b;
    int rubbing = 0;
    double stopped = 0;
    bool anyLost = false;
    Sum all, lost;
    for (Joint& joint : group) {
        for (int i = 0; i < joint.count; ++i) {
            Row& row = group.rows[joint.first + i];
            row.by1 = row.by2 = 0;
            if (row.pushed == 0 && row.rubbed1 == 0 && row.rubbed2 == 0) continue;
            prepareToPush(joint, group.rows + joint.first, a, b);
            ++rubbing;
            const Vec3 sliding = b.velocityAt(row.armB) - a.velocityAt(row.armA);
            const double along1 = dot(sliding, joint.across1), along2 = dot(sliding, joint.across2);
            double wanted1 = row.rubbed1 - row.rubbing11 * along1 - row.rubbing12 * along2;
            double wanted2 = row.rubbed2 - row.rubbing12 * along1 - row.rubbing22 * along2;
            const double most = joint.friction * row.pushed;
            if (wanted1 * wanted1 + wanted2 * wanted2 > most * most) {
                // It slides. What would stop this point does not go straight against the way it slides, but friction must.
                wanted1 = row.rubbed1 - row.rubbingLeast * along1;
                wanted2 = row.rubbed2 - row.rubbingLeast * along2;
                const double size = std::sqrt(wanted1 * wanted1 + wanted2 * wanted2);
                if (size > most) {
                    wanted1 *= most / size;
                    wanted2 *= most / size;
                }
                // What it can no longer hold, because less presses on it, is gone whatever the share is.
                const double held = std::sqrt(row.rubbed1 * row.rubbed1 + row.rubbed2 * row.rubbed2);
                if (held > most) {
                    const double kept = most / held;
                    anyLost = true;
                    lost.add(row, joint.across1 * (row.rubbed1 * (kept - 1)) + joint.across2 * (row.rubbed2 * (kept - 1)));
                    row.rubbed1 *= kept;
                    row.rubbed2 *= kept;
                }
            }
            row.by1 = wanted1 - row.rubbed1;
            row.by2 = wanted2 - row.rubbed2;
            all.add(row, joint.across1 * row.by1 + joint.across2 * row.by2);
            stopped -= along1 * row.by1 + along2 * row.by2;
        }
    }
    if (rubbing == 0) return;
    double share = 1;
    if (rubbing > 1) {
        const Gain gain = gainOf(a, b, all.newtonSeconds, all.turningA, all.turningB);
        const double gained = dot(all.newtonSeconds, gain.b.velocity - gain.a.velocity) + dot(all.turningB, gain.b.spin) -
                              dot(all.turningA, gain.a.spin);
        if (gained > 0) share = std::clamp(stopped / gained, 1.0 / rubbing, 1.0);
    }
    for (const Joint& joint : group) {
        for (Row* row = group.rows + joint.first; row < group.rows + joint.first + joint.count; ++row) {
            row->rubbed1 += share * row->by1;
            row->rubbed2 += share * row->by2;
        }
    }
    if (anyLost) lost.give(group, 1);
    all.give(group, share);
}

const int kMostTogether = ContactPoints::kMost + kMostStops;

struct Together {
    double pushed = 0, most = INFINITY, missing = 0, give = 0;
    double coupling[kMostTogether];
    Row* row = nullptr;
    Linkage::EndStop stop;
};

void agreeAtOnce(const Joint& joint, Row* rows, Mover& a, Mover& b) {
    Together all[kMostTogether];
    int count = 0;
    const auto isPushing = [&](int i) { return rows[i].counts && rows[i].pushed > 0 && rows[i].normalMass > 0; };
    for (int i = 0; i < joint.count; ++i) {
        if (!isPushing(i)) continue;
        Row& row = rows[i];
        Together& each = all[count++];
        each.row = &row;
        each.pushed = row.pushed;
        each.most = joint.mostPushed;
        each.give = row.give / row.share * row.coupling[i];
        each.missing = row.opening - joint.openingSpeed(row, a, b) - each.give * row.pushed;
        for (int k = 0, at = 0; k < joint.count; ++k) {
            if (isPushing(k)) each.coupling[at++] = row.coupling[k];
        }
    }
    const int points = count;
    const Mover& hung = a.linkage ? a : b;
    Linkage& linkage = *hung.linkage;
    for (int link = hung.link; link >= linkage.firstHinge() && count < points + kMostStops; link = linkage.linkAbove(link)) {
        const std::optional<Linkage::EndStop> stop = linkage.endStopOf(link);
        if (!stop || linkage.stoppedAt(*stop) <= 0) continue;
        Together& each = all[count];
        each.stop = *stop;
        each.pushed = linkage.stoppedAt(*stop);
        each.missing = stop->wanted - linkage.speedAt(*stop);
        const Twist gained = linkage.twistGained(hung.link, *stop);
        const Gain gain = a.linkage ? Gain{gained, {}} : Gain{{}, gained};
        for (int i = 0; i <= count; ++i) {
            const Row* const row = all[i].row;
            all[i].coupling[count] = each.coupling[i] =
                row ? dot(joint.normal, gain.opening(row->armA, row->armB)) : linkage.speedGained(*stop, all[i].stop);
        }
        ++count;
    }
    int pushing[kMostTogether], left = count;
    std::iota(pushing, pushing + count, 0);
    while (left > 1) {
        double cells[kMostTogether][kMostTogether], change[kMostTogether];
        for (int i = 0; i < left; ++i) {
            const Together& each = all[pushing[i]];
            for (int k = 0; k < left; ++k) cells[i][k] = each.coupling[pushing[k]];
            cells[i][i] += each.give + kLeastOwn * cells[i][i];
            change[i] = each.missing;
        }
        for (int i = 0; i < left; ++i) {
            for (int below = i + 1; below < left; ++below) {
                const double times = cells[below][i] / cells[i][i];
                for (int k = i; k < left; ++k) cells[below][k] -= times * cells[i][k];
                change[below] -= times * change[i];
            }
        }
        for (int i = left - 1; i >= 0; --i) {
            for (int k = i + 1; k < left; ++k) change[i] -= cells[i][k] * change[k];
            change[i] /= cells[i][i];
        }
        double share = 1;
        int stops = -1;
        const auto end = [&](int i) { return change[i] < 0 ? 0 : all[pushing[i]].most; };
        for (int i = 0; i < left; ++i) {
            const double way = end(i) - all[pushing[i]].pushed;
            if (std::fabs(change[i]) * share > std::fabs(way)) {
                share = way / change[i];
                stops = i;
            }
        }
        for (int i = 0; i < left; ++i) {
            Together& each = all[pushing[i]];
            const double pushed = i == stops ? end(i) : std::clamp(each.pushed + share * change[i], 0.0, each.most), added = pushed - each.pushed;
            each.pushed = pushed;
            for (int k = 0; k < count; ++k) all[k].missing -= (each.coupling[k] + (k == pushing[i] ? each.give : 0)) * added;
        }
        if (stops < 0) break;
        pushing[stops] = pushing[--left];
    }
    double push = 0;
    Vec3 turningA, turningB;
    for (Together* each = all; each < all + count; ++each) {
        if (!each->row) {
            linkage.pushAtEnd(each->stop, each->pushed - linkage.stoppedAt(each->stop));
            continue;
        }
        const double added = each->pushed - each->row->pushed;
        each->row->pushed = each->pushed;
        push += added;
        turningA = turningA + each->row->turnA * added;
        turningB = turningB + each->row->turnB * added;
    }
    a.pushAndTurn(joint.normal * -push, turningA * -1, b);
    b.pushAndTurn(joint.normal * push, turningB, a);
    a.refresh();
}

// Pushes at the points of one joint until each opens as fast as it should, or no longer pushes. They are solved together: if
// each were left as the first round makes it, a box would lean towards the corner that comes last. A change that makes no
// point open faster or slower by more than `fine` ends it. False if there was none but such.
bool pushTogether(Joint& joint, Row* rows, Mover& a, Mover& b, int rounds, double fine) {
    double opening[ContactPoints::kMost]{}, pushedBefore[ContactPoints::kMost];
    bool mayPush = false;
    for (int i = 0; i < joint.count; ++i) {
        if (rows[i].counts) opening[i] = joint.openingSpeed(rows[i], a, b);
        pushedBefore[i] = rows[i].pushed;
        mayPush |= rows[i].counts && (rows[i].pushed > 0 || opening[i] < rows[i].opening);
    }
    if (!mayPush) return false;
    prepareToPush(joint, rows, a, b);
    bool changes = true, hasChanged = false, isPushed = false;
    for (int round = 0; changes && round < (joint.count > 1 ? rounds : 1); ++round) {
        changes = false;
        for (int i = 0; i < joint.count; ++i) {
            Row& row = rows[i];
            if (!row.counts) continue;
            const double change = -row.normalMass * row.share * (opening[i] - row.opening) - row.give * row.pushed;
            const double pushed = std::clamp(row.pushed + change, 0.0, joint.mostPushed), added = pushed - row.pushed;
            if (added == 0) continue;
            isPushed = true;
            changes |= std::fabs(added) * row.coupling[i] > fine;
            hasChanged |= changes;
            row.pushed = pushed;
            for (int k = 0; k < joint.count; ++k) opening[k] += row.coupling[k] * added;
        }
    }
    if (!isPushed) return false;
    double push = 0;
    Vec3 turningA, turningB;
    for (int i = 0; i < joint.count; ++i) {
        const double added = rows[i].pushed - pushedBefore[i];
        push += added;
        turningA = turningA + rows[i].turnA * added;
        turningB = turningB + rows[i].turnB * added;
    }
    a.pushAndTurn(joint.normal * -push, turningA * -1, b);
    b.pushAndTurn(joint.normal * push, turningB, a);
    if (joint.isLinked) a.refresh();  // Both may be links of one arm.
    return hasChanged;
}

bool movesAsOne(const Joint& joint, const Row* rows) {
    for (int i = 0; i < joint.count; ++i) {
        for (int k = 0; k < i; ++k) {
            const double both = rows[i].coupling[i] * rows[k].coupling[k];
            if (rows[i].coupling[k] < kAsOne * std::sqrt(both)) return false;
        }
    }
    return true;
}

bool agreesAtOnce(const Group& group) {
    if (!group.a.linkage == !group.b.linkage) return false;
    const Mover& hung = group.a.linkage ? group.a : group.b;
    const Linkage& linkage = *hung.linkage;
    if (linkage.isLed() || linkage.isLoose() || !linkage.goesStraight(hung.link)) return false;
    return std::all_of(group.begin(), group.end(), [&](Joint& joint) {
        if (!joint.isCalm || joint.count < kFace) return false;
        Row* const rows = group.rows + joint.first;
        prepareToPush(joint, rows, group.a, group.b);
        return movesAsOne(joint, rows);
    });
}

[[gnu::noinline]] void agreeOn(const Group& group, int rounds) {
    const bool isOne = group.count() == 1;
    bool changes = true;
    for (int round = 0; changes && round < (isOne ? kAgreeing + 1 : rounds); ++round) {
        changes = false;
        for (Joint& joint : group) {
            Row* const rows = group.rows + joint.first;
            const bool isOff = pushTogether(joint, rows, group.a, group.b, 1, kAgreed);
            if (isOff && round < kAgreeing) agreeAtOnce(joint, rows, group.a, group.b);
            changes |= isOff;
        }
    }
}

bool pushTogether(const Group& group, int rounds, double fine) {
    if (group.count() == 1) {
        return pushTogether(*group.first, group.rows + group.first->first, group.a, group.b, rounds, fine);
    }
    bool changes = true, hasChanged = false;
    for (int round = 0; changes && round < rounds; ++round) {
        changes = false;
        for (Joint& joint : group) changes |= pushTogether(joint, group.rows + joint.first, group.a, group.b, 1, fine);
        hasChanged |= changes;
    }
    return hasChanged;
}

// `pushesApart` is off the second time round. What the spring added to the speed is taken out again then, so that things
// that were inside each other are not thrown.
void press(const Group& group, const Spring& spring, bool pushesApart, double partBegan) {
    bool anyCounts = false;
    for (Joint& joint : group) {
        for (int i = 0; i < joint.count; ++i) {
            Row& row = group.rows[joint.first + i];
            const double gap = joint.gapNow(row, group.a, group.b);
            row.opening = 0;
            row.share = 1;
            row.give = 0;
            row.counts = true;
            if (gap > 0) {
                row.opening = -gap / kPartSeconds;           // It may close, but no more than that.
                row.counts = pushesApart || row.pushed > 0;  // If they have not met yet, that is for the next part.
            } else if (pushesApart) {
                row.opening = std::min(-gap * spring.speedPerMetre, kFastestWayOut);
                row.share = spring.share;
                row.give = spring.give;
            }
            anyCounts |= row.counts;
            if (joint.pressesFrom >= 0 || !row.counts) continue;
            const double opening = joint.openingSpeed(row, group.a, group.b);
            if (opening < row.opening) {
                joint.pressesFrom = partBegan + (gap > 0 ? std::min(gap / -opening, kPartSeconds) : 0);
            }
        }
    }
    if (!anyCounts) return;
    const int kRounds = group.count() > 1 ? 16 : 4;  // Several touches take longer to agree.
    if (group.isLinked() && agreesAtOnce(group)) {
        agreeOn(group, kRounds);
    } else {
        pushTogether(group, kRounds, 0);
    }
    for (const Joint& joint : group) {
        for (int i = 0; i < joint.count; ++i) {
            if (group.rows[joint.first + i].pushed > 0) group.a.isPushed = group.b.isPushed = true;
        }
    }
}

void solve(const Group& group, const Spring& spring, bool pushesApart, double partBegan) {
    group.a.refresh();
    group.b.refresh();
    for (Joint& joint : group) {
        if (joint.rollingLever > 0) resistRolling(joint, group.rows + joint.first, group.a, group.b);
    }
    press(group, spring, pushesApart, partBegan);
    if (group.rubs()) rub(group);
}

// Whether one more push at one of its points would still make that open or close faster by more than `fine`.
bool disagrees(const Group& group) {
    group.a.refresh();
    group.b.refresh();
    for (const Joint& joint : group) {
        for (const Row* row = group.rows + joint.first; row < group.rows + joint.first + joint.count; ++row) {
            if (!row->counts || (joint.isLinked && row->normalMass == 0)) continue;  // Or no push moves it.
            const double held = row->pushed > 0 ? row->pushed / row->normalMass : 0;  // What taking the push away would change.
            const double faster = -row->share * (joint.openingSpeed(*row, group.a, group.b) - row->opening) - row->give * held;
            if (faster > group.fine || std::min(-faster, held) > group.fine) return true;
        }
    }
    return false;
}

// Most groups agree soon, and then nothing pushes their two any more. Those need not be asked again.
bool stillDisagrees(Group& group) {
    if (group.agreedA == group.a.timesPushed && group.agreedB == group.b.timesPushed) return false;
    if (disagrees(group)) return true;
    if (!group.isLinked()) {
        group.agreedA = group.a.timesPushed;
        group.agreedB = group.b.timesPushed;
    }
    return false;
}

// When two things that already touch go much deeper into each other in this step. When one end of a long thing hits, the
// other may slam down so fast that it is deep inside before it counts as touching.
std::optional<double> timeUntilDeep(const Moving& a, const Moving& b, Vec3 normal) {
    const double deep = allowedDepth(std::min(a.placed.shape->smallestSide, b.placed.shape->smallestSide));
    const auto gapAfter = [&](double seconds) {
        return nearest(a.after(seconds), b.after(seconds), normal, {0, true}).gap;
    };
    double early = 0, late = World::kStepSeconds;
    const double last = gapAfter(late);
    if (last >= -deep) return std::nullopt;
    const double least = std::min(gapAfter(0), 0.0) - deep;
    if (last >= least) return std::nullopt;
    const int kHalvings = 6;
    for (int i = 0; i < kHalvings; ++i) {
        const double middle = (early + late) / 2;
        (gapAfter(middle) >= least ? early : late) = middle;
    }
    return early;
}

std::optional<double> timeUntilPassing(const Moving& a, const Moving& b) {
    const double deep = allowedDepth(std::min(a.placed.shape->smallestSide, b.placed.shape->smallestSide));
    const Nearest now = nearest(a.placed, b.placed, {}, {1e300, true});
    const double least = std::min(now.gap, 0.0) - 2 * deep;
    const std::optional<double> time = timeUntilNearer(a, b, least, World::kStepSeconds, &now);
    if (!time || nearest(a.after(*time), b.after(*time), now.normal, {1e300, true}).gap > least + deep) return std::nullopt;
    return time;
}

bool isHit(const Row& row) { return row.pushed > 0 && row.approach < -kSlowestBounce; }

bool isHit(const Group& group) {
    return std::any_of(group.begin(), group.end(), [&](const Joint& joint) {
        const Row* const first = group.rows + joint.first;
        return joint.mayHit && std::any_of(first, first + joint.count, [](const Row& row) { return isHit(row); });
    });
}

// False if it is done.
bool bounce(const Group& group) {
    for (const Joint& joint : group) {
        for (Row* row = group.rows + joint.first; row < group.rows + joint.first + joint.count; ++row) {
            row->opening = -joint.restitution * row->approach;
            row->share = 1;
            row->give = 0;
            row->counts = isHit(*row);
        }
    }
    group.a.refresh();
    group.b.refresh();
    const int kRounds = 16;  // More than to press. A hit is over at once and nothing sets it right later.
    const bool changes = pushTogether(group, kRounds, kFineBounce);
    if (group.rubs()) rub(group);
    return changes;
}

struct Before {
    Vec3 velocity, spin;
    Quat turn;
};

struct Bouncing {
    int body = 0, leader = 0;
    Vec3 velocity, spin;
    bool isDriven = false;
};

bool isPushing(const Group& group) {
    return std::any_of(group.begin(), group.end(), [&](const Joint& joint) {
        const Row* const row = group.rows + joint.first;
        return std::any_of(row, row + joint.count, [](const Row& each) { return each.pushed > 0; });
    });
}

int firstBodyOf(const Linkage& linkage) { return linkage.bodyOf(linkage.firstWithBody()); }

void joinBouncing(const std::vector<const Group*>& hits, bool joinsHinged, const std::vector<Mover>& movers, std::vector<int>& places,
                  std::vector<Bouncing>& all) {
    for (const Bouncing& each : all) places[each.body] = -1;
    all.clear();
    const auto leaderOf = [&](int at) {
        while (all[at].leader != at) at = all[at].leader = all[all[at].leader].leader;
        return at;
    };
    const auto placeOf = [&](int body) {
        const Mover& mover = movers[body];
        if (!mover.isFree || (mover.linkage && (!joinsHinged || mover.linkage->isDriven()))) return -1;
        if (mover.linkage) body = firstBodyOf(*mover.linkage);
        if (places[body] < 0) {
            places[body] = static_cast<int>(all.size());
            all.push_back({body, places[body], mover.velocity, mover.spin, false});
        }
        return places[body];
    };
    const auto drives = [&](const Mover& mover) {
        return mover.linkage || (!mover.isFree && dot(mover.velocity, mover.velocity) + dot(mover.spin, mover.spin) > 0);
    };
    for (const Group* const group : hits) {
        const int atA = placeOf(group->first->a), atB = placeOf(group->first->b);
        if (atA >= 0 && atB >= 0) {
            const int first = leaderOf(atA), second = leaderOf(atB);
            all[std::max(first, second)].leader = std::min(first, second);
        } else if (atA >= 0 || atB >= 0) {
            if (drives(atA >= 0 ? group->b : group->a)) all[std::max(atA, atB)].isDriven = true;
        }
    }
    for (size_t i = 0; i < all.size(); ++i) {
        all[i].leader = leaderOf(static_cast<int>(i));
        if (all[i].isDriven) all[all[i].leader].isDriven = true;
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
        const MainAxes axes = mainAxesOf(mass.inertia);
        body.givenAxes = opposite(Pose{mass.centre, axes.turn});
        body.mass = mass.kg;
        body.inverseMass = 1 / mass.kg;
        body.inertia = axes.inertia;
        body.inverseInertia = {1 / axes.inertia.x, 1 / axes.inertia.y, 1 / axes.inertia.z};
        body.turnsAlike = axes.inertia.x == axes.inertia.y && axes.inertia.y == axes.inertia.z;
        const Vec3 inertia = axes.inertia;
        const auto [least, most] = std::minmax({inertia.x, inertia.y, inertia.z});
        const Shape& first = *plan.pieces[0].shape;
        body.isRound = plan.pieces.size() == 1 && first.kind == Shape::Kind::Cylinder && first.half.x == first.half.y;
        const double kSlender = 20;
        if (most > kSlender * least) {
            body.longAxis = inertia.x == least ? Vec3{1, 0, 0} : inertia.y == least ? Vec3{0, 1, 0} : Vec3{0, 0, 1};
        }
        body.velocity = plan.velocity;
        body.spin = plan.spin;
    }
    const Pose own = start * opposite(body.givenAxes);
    body.position = body.positionBefore = own.position;
    body.turn = body.turnBefore = own.turn;

    const int number = bodyCount();
    body.firstPiece = static_cast<int>(pieces_.size());
    body.smallestSide = 1e300;
    for (const Piece& piece : plan.pieces) {
        const Pose inBody = body.givenAxes * piece.pose;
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
void World::feedMotors() {
    if (supplies_.empty()) return;
    std::vector<double> perVolt(supplies_.size()), byTurning(supplies_.size());
    for (const Hinge& hinge : hinges_) {
        if (hinge.supply < 0 || !hinge.motor) continue;
        const double share = hinge.drive * hinge.motor->ampsPerVolt();
        perVolt[hinge.supply] += share * hinge.drive;
        byTurning[hinge.supply] += share * hinge.speed / hinge.motor->speedPerVolt;
    }
    for (size_t i = 0; i < supplies_.size(); ++i) {
        const PowerSupply& plan = supplies_[i].plan;
        supplies_[i].volts = std::clamp((plan.volts + plan.ohms * byTurning[i]) / (1 + plan.ohms * perVolt[i]), 0.0, plan.volts);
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
    hinge.above = a.hinge;
    hinge.tree = hingeCount();
    hinge.slides = plan.slides;
    if (a.hinge >= 0) {
        hinge.base = hinges_[a.hinge].base;
        hinge.tree = hinges_[a.hinge].tree;
    } else if (a.isTreeBase) {
        hinge.base = plan.bodyA;
        for (const Hinge& other : hinges_) {
            if (other.base == hinge.base) hinge.tree = other.tree;
        }
    }
    hinge.inAbove = isInTree(a) ? a.givenAxes * plan.inA : pose(plan.bodyA) * plan.inA;
    hinge.bodyInside = opposite(b.givenAxes * plan.inB);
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
    b.hangsOn = plan.bodyA;
    hinges_.push_back(hinge);

    // Those above it need not be in order in the world, but they are in this list.
    std::vector<int> above;
    for (int i = b.hinge; i >= 0; i = hinges_[i].above) above.insert(above.begin(), i);
    placeOnHinges(above);
    return b.hinge;
}

std::vector<Linkage> World::linkagesOf(const std::vector<int>& hinges) {
    std::map<int, std::vector<int>> trees;
    for (int hinge : hinges) trees[hinges_[hinge].tree].push_back(hinge);
    std::vector<Linkage> linkages;
    linkages.reserve(trees.size());
    for (auto& [tree, own] : trees) {
        std::optional<TreeBase> base;
        if (const int number = hinges_[tree].base; number >= 0) {
            const Body& body = bodies_[number];
            base = {number, {body.position, body.turn}, body.motion == Motion::Still, {body.velocity, body.spin}, body.mass, body.inertia};
        }
        linkages.emplace_back(hinges_, std::move(own), base, settings_.gravity, kPartSeconds);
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
        if (other == baseOfTree || bodies_[other].hangsOn >= 0 || !areInsideEachOther({baseOfTree, other}, kTangledMetres)) continue;
        const bool hasHinges = std::any_of(hinges_.begin(), hinges_.end(), [&](const Hinge& hinge) { return treeOf(hinge.body) == other; });
        if (!hasHinges && carries(other, baseOfTree)) continue;
        if (!hasHinges) things.push_back(other);
        tangle(baseOfTree, other);
    }
    for (int body = 0; body < count; ++body) {
        if (treeOf(body) != baseOfTree) continue;
        for (int other = 0; other < count; ++other) {
            const Body &link = bodies_[body], &thing = bodies_[other];
            const bool isLoose = thing.motion == Motion::Free && !isInTree(thing);
            const std::pair<int, int> both = std::minmax({body, other});
            if (isLoose || body == other || link.hangsOn == other || thing.hangsOn == body) continue;
            if (std::count(wedged_.begin(), wedged_.end(), both) > 0) continue;
            if (nearestOf(body, other).gap < -kWedgedMetres) wedged_.push_back(both);
        }
    }
    if (things.empty()) return;
    const auto touchAgain = [&](int thing) {
        const std::pair<int, int> both = std::minmax({baseOfTree, thing});
        tangled_.erase(std::find(tangled_.begin(), tangled_.end(), both));
    };
    for (int thing : things) touchAgain(thing);
    if (!isThrown(baseOfTree, things, true)) return;
    for (int thing : things) tangle(baseOfTree, thing);
    const bool fallsAnyway = isThrown(baseOfTree, {}, true);
    for (int thing : things) {
        touchAgain(thing);
        const bool isAlone = things.size() == 1;
        if ((!isAlone && !isThrown(baseOfTree, {thing}, true)) || (fallsAnyway && !isThrown(baseOfTree, {thing}, false))) continue;
        tangle(baseOfTree, thing);
    }
}

void World::keepOnlyWhatTouches(int baseOfTree, const std::vector<int>& things) {
    std::vector<int> own = things;
    for (int body = 0; body < bodyCount(); ++body) {
        if (treeOf(body) == baseOfTree) own.push_back(body);
    }
    std::vector<char> stays(bodies_.size());
    for (int body = 0; body < bodyCount(); ++body) {
        const int tree = treeOf(body);
        if (bodies_[body].motion != Motion::Free || stays[tree]) continue;
        stays[tree] = std::count(own.begin(), own.end(), body) > 0 || std::any_of(own.begin(), own.end(), [&](int each) {
            const std::pair<int, int> trees = std::minmax({tree, treeOf(each)});
            return std::count(tangled_.begin(), tangled_.end(), trees) == 0 && nearestOf(each, body).gap < kTangledMetres;
        });
    }
    const auto isOut = [&](const std::pair<int, int>& trees) {
        const bool staysFirst = stays[trees.first], staysSecond = stays[trees.second];
        if (staysFirst != staysSecond) bodies_[staysFirst ? trees.second : trees.first].isAside = true;
        return !staysFirst || !staysSecond;
    };
    tangled_.erase(std::remove_if(tangled_.begin(), tangled_.end(), isOut), tangled_.end());
    for (int body = 0; body < bodyCount(); ++body) {
        const int tree = treeOf(body);
        if (bodies_[body].motion == Motion::Free && !stays[tree]) bodies_[body].motion = Motion::Still;
        bodies_[body].isAside = bodies_[tree].isAside;
    }
}

bool World::isThrown(int baseOfTree, const std::vector<int>& things, bool hasWeight) const {
    World trial = *this;
    trial.keepOnlyWhatTouches(baseOfTree, things);
    if (!hasWeight) trial.settings_.gravity = {};
    for (Hinge& hinge : trial.hinges_) {
        hinge.goal = {hinge.angle, 0};
        hinge.speed = 0;
    }
    for (Body& body : trial.bodies_) body.velocity = body.spin = {};
    const auto speedOf = [](const Body& body) {
        const double way = length(body.position - body.positionBefore) + length(wayBetween(body.turnBefore, body.turn)) * body.reach;
        return std::max(way * kStepsPerSecond, length(body.velocity) + length(body.spin) * body.reach);
    };
    std::vector<double> highest(things.size(), -INFINITY);
    std::vector<int> fastSteps(things.size());
    int calmSteps = 0;
    for (int step = 0; step < kTrialSeconds * kStepsPerSecond && calmSteps < kCalmSteps; ++step) {
        trial.step();
        double fastest = 0;
        for (int body = 0; body < bodyCount(); ++body) {
            if (treeOf(body) == baseOfTree) fastest = std::max(fastest, speedOf(trial.bodies_[body]));
        }
        if (fastest > kThrown) return true;
        for (size_t i = 0; i < things.size(); ++i) {
            const Body& loose = trial.bodies_[things[i]];
            const double speed = length(loose.position - loose.positionBefore) * kStepsPerSecond;
            const double height = -dot(trial.settings_.gravity, loose.position + loose.positionBefore) / 2;
            highest[i] = std::max(highest[i], height);
            const double pushed = speed * speed - 2 * (highest[i] - height);
            fastSteps[i] = pushed > kThrown * kThrown ? fastSteps[i] + 1 : 0;
            if (pushed > kThingThrown * kThingThrown || fastSteps[i] > kFastSteps) return true;
            fastest = std::max(fastest, speedOf(loose));
        }
        calmSteps = fastest < kCalm ? calmSteps + 1 : 0;
    }
    return false;
}

Nearest World::nearestOf(int bodyA, int bodyB) const {
    Nearest least;
    least.gap = INFINITY;
    const auto reachOf = [](const Shape& shape) { return shape.kind == Shape::Kind::Floor ? INFINITY : shape.coreReach + 2 * shape.margin; };
    for (int a = bodies_[bodyA].firstPiece; a < pieceCount() && pieces_[a].body == bodyA; ++a) {
        const Placed placedA = moving(pieces_[a]).placed;
        for (int b = bodies_[bodyB].firstPiece; b < pieceCount() && pieces_[b].body == bodyB; ++b) {
            if (std::binary_search(passing_.begin(), passing_.end(), pairOf(std::min(a, b), std::max(a, b)))) continue;
            const Placed placedB = moving(pieces_[b]).placed;
            const double reach = reachOf(*placedA.shape) + reachOf(*placedB.shape) + kTangledMetres;
            if (length(placedA.position - placedB.position) > reach) continue;
            const Nearest now = nearest(placedA, placedB, {}, {kTangledMetres, true});
            if (now.gap < least.gap) least = now;
        }
    }
    return least;
}

bool World::carries(int body, int base) const {
    const bool isLoose = bodies_[body].motion == Motion::Free;
    if (isInTree(bodies_[body]) || (isLoose && bodies_[base].motion != Motion::Free)) return false;
    const Nearest near = nearestOf(body, base);
    if (isLoose && near.gap < -kTangledMetres) return false;
    return near.gap < kTangledMetres && dot(near.normal, settings_.gravity) < -0.7 * length(settings_.gravity);
}

void World::leadApart() {
    for (const auto& [first, second] : tangled_) {
        const auto isLoose = [this](int body) { return bodies_[body].motion == Motion::Free && !isInTree(bodies_[body]); };
        if (!isLoose(first) && !isLoose(second)) continue;
        const int body = isLoose(first) ? first : second, tree = body == first ? second : first;
        Body& thing = bodies_[body];
        Vec3 out, away;
        double deep = 0;
        for (const PlacedPiece& piece : pieces_) {
            if (treeOf(piece.body) != tree) continue;
            const Placed inWay = moving(piece).placed;
            for (int own = thing.firstPiece; own < pieceCount() && pieces_[own].body == body; ++own) {
                const Nearest near = nearest(inWay, moving(pieces_[own]).placed, {}, {0, true});
                if (near.gap >= 0) continue;
                deep -= near.gap;
                out = out - near.normal * near.gap;
                away = away - (thing.position - inWay.position) * near.gap;
            }
        }
        if (length(out) < deep / 2) out = away;
        const Vec3 up = normalize(settings_.gravity * -1);
        out = normalize(out - up * std::min(dot(out, up), 0.0));
        if (deep == 0 || dot(out, out) == 0) continue;
        const double along = dot(thing.velocity, out);
        const Vec3 rest = thing.velocity - out * along, astray = rest - up * std::min(dot(rest, up), 0.0);
        const double tooFast = std::max(1 - kFastestWayOut / std::max(length(astray), 1e-9), 0.0);
        const Vec3 change = out * std::max(kFastestWayOut - along, 0.0) - astray * tooFast;
        wake(body);
        thing.velocity = thing.velocity + change * std::min(kLeadingOut * kStepSeconds / std::max(length(change), 1e-9), 1.0);
    }
}

int World::inWayOfArmOnPath(int bodyA, int bodyB) const {
    const Body &a = bodies_[bodyA], &b = bodies_[bodyB];
    const bool isLedA = a.isOnPath || givesWay(a), isLedB = b.isOnPath || givesWay(b);
    if (isLedA == isLedB || !isInTree(a) || !isInTree(b)) return -1;
    return isLedA ? bodyB : bodyA;
}

// An arm that goes where it likes pushes others away. One that cannot get out of its way would be pressed through its own end
// stops, so once it is that deep in it, they go through each other.
void World::letPassWhatIsCrushed() {
    for (const Contact& contact : contacts_) {
        if (inWayOfArmOnPath(contact.bodyA, contact.bodyB) < 0) continue;
        const bool isDeep = std::any_of(contact.pushes.begin(), contact.pushes.end(),
                                        [](const Push& push) { return push.gap < -kTangledMetres; });
        if (isDeep) tangle(treeOf(contact.bodyA), treeOf(contact.bodyB));
    }
}

void World::giveWayToWhatTouches() {
    for (const Contact& contact : contacts_) {
        for (const int body : {contact.bodyA, contact.bodyB}) {
            if (contact.touches && givesWay(bodies_[body])) hinges_[bodies_[body].hinge].isOnPath = false;
        }
    }
}

void World::tangle(int treeA, int treeB) {
    const std::pair<int, int> both = std::minmax({treeA, treeB});
    if (std::count(tangled_.begin(), tangled_.end(), both) == 0) tangled_.push_back(both);
}

int World::treeOf(int body) const {
    while (bodies_[body].hangsOn >= 0) body = bodies_[body].hangsOn;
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

void World::touchAgainOnceApart() {
    const auto areApart = [this](const std::pair<int, int>& both) { return !areInsideEachOther(both, 0); };
    tangled_.erase(std::remove_if(tangled_.begin(), tangled_.end(), areApart), tangled_.end());
    const auto isOut = [this](const std::pair<int, int>& both) {
        const std::pair<int, int> trees = std::minmax({treeOf(both.first), treeOf(both.second)});
        const bool touchesNot = std::count(tangled_.begin(), tangled_.end(), trees) > 0;
        return !touchesNot && nearestOf(both.first, both.second).gap >= 0;
    };
    wedged_.erase(std::remove_if(wedged_.begin(), wedged_.end(), isOut), wedged_.end());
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
    noteWhatIsOnPath();
    wake(hinges_[hinge].body);
}

void World::setGivesWay(int hinge, bool givesWay) {
    hinges_[hinge].givesWay = givesWay;
    noteWhatIsOnPath();
}

bool World::isTouched(int hinge) const {
    const int body = hinges_[hinge].body;
    return std::any_of(contacts_.begin(), contacts_.end(), [&](const Contact& contact) {
        return contact.touches && (contact.bodyA == body || contact.bodyB == body);
    });
}

void World::noteWhatIsOnPath() {
    for (const Hinge& each : hinges_) {
        const bool isAboveOnPath = each.above >= 0 ? bodies_[hinges_[each.above].body].isOnPath
                                                   : each.base < 0 || bodies_[each.base].motion == Motion::Still;
        bodies_[each.body].isOnPath = each.isOnPath && !each.givesWay && isAboveOnPath;
    }
}

void World::holdAt(int body, const Pose& pose) {
    Body& own = bodies_[body];
    if ((own.motion != Motion::Free && !own.isHeld) || own.hinge >= 0) return;
    const Pose there = pose * opposite(own.givenAxes);
    own.motion = Motion::Still;
    own.isHeld = true;
    own.isAsleep = false;
    own.position = own.positionBefore = there.position;
    own.turn = own.turnBefore = there.turn;
    own.velocity = own.spin = {};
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
    std::vector<int> own;
    for (int i = 0; i < hingeCount(); ++i) {
        if (hinges_[i].base == base) {
            own.push_back(i);
            wake(hinges_[i].body);
        }
    }
    placeOnHinges(own);
    noteWhatIsOnPath();
}

void World::putAt(int hinge, double angle) {
    Hinge& own = hinges_[hinge];
    own.angle = own.angleBefore = own.goal.angle = angle;
    own.speed = own.goal.speed = own.stopped = own.rubbed = 0;
    std::vector<int> all(hinges_.size());
    std::iota(all.begin(), all.end(), 0);
    placeOnHinges(all);
    wake(own.body);
}

Pose World::pose(int body) const {
    const Body& found = bodies_[body];
    return Pose{found.position, found.turn} * found.givenAxes;
}

Pose World::poseBefore(int body) const {
    const Body& found = bodies_[body];
    return Pose{found.positionBefore, found.turnBefore} * found.givenAxes;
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
        for (int i = 0; i < contact.pushes.count; ++i) {
            const Push& push = contact.pushes[i];
            touch.gapMetres = std::min(touch.gapMetres, push.gap);
            sum = sum + bodies_[contact.bodyA].position + push.armA;
            pushed += push.pushed;
        }
        touch.point = sum * (1.0 / contact.pushes.count);
        touch.forceNewtons = pushed / kPartSeconds;
        found.push_back(touch);
    }
    return found;
}

std::vector<PressedPoint> World::pressedPoints() const {
    std::vector<PressedPoint> found;
    for (const Contact& contact : contacts_) {
        const Body &a = bodies_[contact.bodyA], &b = bodies_[contact.bodyB];
        for (const Push& push : contact.pushes) {
            if (push.pushed <= 0) continue;
            const Vec3 apart = b.velocity + cross(b.spin, push.armB) - a.velocity - cross(a.spin, push.armA);
            found.push_back({contact.bodyA, contact.bodyB, (a.position + push.armA + b.position + push.armB) * 0.5, contact.normal,
                             push.pushed / kPartSeconds, push.rubbed * (1 / kPartSeconds), contact.friction,
                             apart - contact.normal * dot(apart, contact.normal)});
        }
    }
    return found;
}

void World::step() {
    aimAlongPaths();
    touchAgainOnceApart();
    leadApart();
    std::vector<Moving> pieces = movingPieces();
    std::vector<NearPair> near = pairsThatAreNear(pieces);
    std::vector<double> waysAhead;
    for (const Body& body : bodies_) waysAhead.push_back(wayAhead(body));
    std::vector<Look> looks(bodies_.size());
    for (int part = 0; part < kParts;) {
        if (part > 0) pieces = movingPieces();
        findContacts(near, pieces, looks, part);
        letPassWhatIsCrushed();
        giveWayToWhatTouches();
        wakeWhatIsTouched();
        part = moveBodies(part, looks);
    }
    stopAtWhatWasMissed(near, waysAhead);
    ++steps_;
    for (Body& body : bodies_) {
        if (!body.path) continue;
        const Pose there = body.path(seconds());
        body.position = there.position;
        body.turn = normalized(there.turn);
    }
    if (settings_.letsThingsSleep) letSleep();
}

void World::aimAlongPaths() {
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

double World::wayAhead(const Body& body) const {
    const double falling = length(settings_.gravity) * kStepSeconds * kStepSeconds;
    return (length(body.velocity) + length(body.spin) * body.reach) * kStepSeconds + falling;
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
        if (body.isAside) continue;
        Bounds bounds{{-1e300, -1e300, -1e300}, {1e300, 1e300, 1e300}, static_cast<int>(i), {}, 1e100};
        if (piece.shape->kind != Shape::Kind::Floor) {
            const Placed& at = pieces[i].placed;
            const double room = wayAhead(body) + 2 * touchingGap(*piece.shape, *piece.shape);
            const Vec3 around{room, room, room};
            bounds.middle = at.position;
            bounds.reach = piece.shape->reach + room;
            bounds.high = Vec3{at.farthest({1, 0, 0}).x, at.farthest({0, 1, 0}).y, at.farthest({0, 0, 1}).z} + around;
            if (piece.shape->kind == Shape::Kind::Polytope) {
                bounds.low = Vec3{at.farthest({-1, 0, 0}).x, at.farthest({0, -1, 0}).y, at.farthest({0, 0, -1}).z} - around;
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
        return std::count(tangled_.begin(), tangled_.end(), trees) > 0;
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
            if (body.hangsOn == pieces_[all[j].piece].body || other.hangsOn == pieces_[all[i].piece].body) continue;
            if (&body == &other || (!canBePushed(body) && !canBePushed(other))) continue;
            // As the rest of its arm, a jaw that gives way goes through what stands still, and no link of its own arm is in its way.
            if ((givesWay(body) || givesWay(other)) &&
                (body.motion == Motion::Still || other.motion == Motion::Still ||
                 treeOf(pieces_[all[i].piece].body) == treeOf(pieces_[all[j].piece].body))) {
                continue;
            }
            if (!isMoving(body) && !isMoving(other)) continue;
            const uint64_t pair = pairOf(all[i].piece, all[j].piece);
            if (std::binary_search(passing_.begin(), passing_.end(), pair)) continue;
            if (!tangled_.empty() && areTangled(pieces_[all[i].piece].body, pieces_[all[j].piece].body)) continue;
            found.push_back(pair);
        }
    }
    std::sort(found.begin(), found.end());
    std::vector<NearPair> pairs(found.size());
    for (size_t i = 0; i < found.size(); ++i) pairs[i].pair = found[i];
    return pairs;
}

void World::findContacts(std::vector<NearPair>& pairs, const std::vector<Moving>& pieces, std::vector<Look>& looks, int part) {
    thread_local std::vector<Contact> keptContacts;
    std::vector<Contact>& found = keptContacts;
    found.clear();
    auto before = contacts_.begin();
    // Between things that both rest nothing changes. Those that were woken in this step are not among the pairs.
    const auto keepThoseBefore = [&](uint64_t pair) {
        for (; before != contacts_.end() && before->pair < pair; ++before) {
            if (part > 0 || (!isMoving(bodies_[before->bodyA]) && !isMoving(bodies_[before->bodyB]))) found.push_back(*before);
        }
    };
    for (NearPair& near : pairs) {
        keepThoseBefore(near.pair);
        const bool isKnown = before != contacts_.end() && before->pair == near.pair;
        const Contact* const known = isKnown ? &*before++ : nullptr;
        const PlacedPiece& pieceA = pieces_[near.pair >> 32];
        const PlacedPiece& pieceB = pieces_[near.pair & 0xffffffffu];
        const Look &lookA = looks[pieceA.body], &lookB = looks[pieceB.body];
        if (!lookA.isDue && !lookB.isDue) {
            if (known) found.push_back(*known);
            continue;
        }
        const double seconds = (kParts - part) * kPartSeconds, ways = lookA.way + lookB.way;
        const double farEnough = farthestToMeet(pieceA, pieceB, seconds) +
                                 kCorner * (pieceA.shape->margin + pieceB.shape->margin);
        const bool isStillFar = part > 0 && near.gap - (ways - near.waysThen) > kSurelyFar * farEnough;
        if (!isStillFar) {
            near.waysThen = ways;
            found.emplace_back();
            if (findContact(near, pieces[near.pair >> 32], pieces[near.pair & 0xffffffffu], known, seconds, found.back())) {
                found.back().presses = part > 0 && known && known->presses;
                continue;
            }
            found.pop_back();
        }
        if (part > 0 && known) {
            near.hasParted = true;
            near.partedAlong = known->normal;
        }
    }
    keepThoseBefore(UINT64_MAX);
    contacts_.swap(found);
    for (Look& look : looks) {
        if (look.isDue) {
            look.isDue = false;
            look.turned = 0;
        }
    }
}

// Two real surfaces that are farther apart than this cannot touch within `seconds`.
double World::farthestToMeet(const PlacedPiece& pieceA, const PlacedPiece& pieceB, double seconds) const {
    const Body &a = bodies_[pieceA.body], &b = bodies_[pieceB.body];
    const double falling = length(settings_.gravity) * seconds * seconds;
    const double turning = length(a.spin) * a.reach + length(b.spin) * b.reach;
    return 2 * touchingGap(*pieceA.shape, *pieceB.shape) + falling + (length(a.velocity - b.velocity) + turning) * seconds;
}

// The solver starts from the pushes of the step before. A point that is new, such as when an edge cuts another corner
// off, takes over from the nearest one that is gone.
void World::carryOver(const Contact& before, Contact& contact) {
    contact.rolled = before.rolled;
    bool isUsed[ContactPoints::kMost]{}, isKnown[ContactPoints::kMost]{};
    const auto take = [&](int from, int to) {
        contact.pushes[to].pushed = before.pushes[from].pushed;
        contact.pushes[to].rubbed = before.pushes[from].rubbed;
        isUsed[from] = isKnown[to] = true;
    };
    for (int i = 0; i < contact.pushes.count; ++i) {
        for (int k = 0; k < before.pushes.count; ++k) {
            if (!isUsed[k] && !isKnown[i] && before.pushes[k].feature == contact.pushes[i].feature) take(k, i);
        }
    }
    for (int k = 0; k < before.pushes.count; ++k) {
        int nearest = -1;
        double least = 1e300;
        for (int i = 0; i < contact.pushes.count; ++i) {
            const double apart = length(contact.pushes[i].armA - before.pushes[k].armA);
            if (!isKnown[i] && apart < least) {
                least = apart;
                nearest = i;
            }
        }
        if (!isUsed[k] && nearest >= 0) take(k, nearest);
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

    const double touching = touchingGap(*pieceA.shape, *pieceB.shape);
    const double falling = length(settings_.gravity) * seconds * seconds;
    const double farthestGap = farthestToMeet(pieceA, pieceB, seconds);
    const double farEnough = farthestGap + kCorner * (pieceA.shape->margin + pieceB.shape->margin);
    const bool areTogether = before && before->presses;
    Corners corners;
    Nearest near = nearest(a.placed, b.placed, before ? before->normal : Vec3{0, 0, 0}, {farEnough, !areTogether}, &corners);
    pair.gap = near.gap;
    if (near.gap > farEnough) return false;

    // Things that are about to meet get the points where they will, or else a ball that only passes an edge would hit it.
    // If they only graze each other, it is where they are nearest: a ball that rolls on over the next table is a hair
    // deeper than its edge.
    double meetsAfter = 0;
    const double closing = (dot(near.normal, a.velocity - b.velocity) + a.turningSpeedAlong(near.normal) +
                            b.turningSpeedAlong(near.normal)) * seconds;
    if (!areTogether && near.gap > -touching / 2 && closing > std::max(near.gap, touching / 10)) {
        // A corner that swings round fast may come and go while the gap as a whole falls. That needs the slower search.
        const double angle = std::max(length(a.spin), length(b.spin)) * seconds;
        const double reach = std::max(bodies_[contact.bodyA].reach, bodies_[contact.bodyB].reach);
        std::optional<double> time;
        if (reach * angle * angle / 8 > allowedDepth(std::min(pieceA.shape->smallestSide, pieceB.shape->smallestSide))) {
            time = timeUntilNearer(a, b, -touching, seconds, &near, &corners);
        }
        meetsAfter = time ? *time : timeOfMeeting(a, b, -touching, seconds, near, corners);
    } else if (rollsUnevenly(*pieceA.shape) || rollsUnevenly(*pieceB.shape) || isSlender(bodies_[contact.bodyA]) ||
               isSlender(bodies_[contact.bodyB])) {
        // The point it stands on moves on while it rolls. With the one from the start of each step an egg would gain height,
        // and a stick that slides over an edge while it turns would sink into it.
        const auto swinging = [&](const Body& body) {
            const Vec3 across = cross(near.normal, body.spin);
            return body.reach * (isSlender(body) ? std::fabs(dot(across, mat3Of(body.turn) * body.longAxis)) : length(across));
        };
        const double inOrOut = std::fabs(dot(near.normal, a.velocity - b.velocity)) + swinging(bodies_[contact.bodyA]) +
                               swinging(bodies_[contact.bodyB]);
        const double farthest = std::min(pieceA.shape->smallestSide, pieceB.shape->smallestSide) / 2;
        meetsAfter = seconds / 2 * inOrOut > farthest ? farthest / inOrOut : seconds / 2;
    }
    Placed placedA = a.after(meetsAfter), placedB = b.after(meetsAfter);
    if (meetsAfter > 0 || !areTogether) near = nearest(placedA, placedB, near.normal, {}, &corners);
    ContactPoints points = contactPoints(placedA, placedB, near, farthestGap);
    const auto risesAgain = [&](const ContactPoint& point) {
        const Vec3 armA = point.onA - a.centre - a.velocity * meetsAfter, armB = point.onB - b.centre - b.velocity * meetsAfter;
        const double opening = dot(points.normal, b.velocity + cross(b.spin, armB) - a.velocity - cross(a.spin, armA));
        const double deep = allowedDepth(std::min(pieceA.shape->smallestSide, pieceB.shape->smallestSide));
        return point.gap - opening * meetsAfter < std::min(pair.gap, 0.0) - deep;
    };
    if (meetsAfter > 0 && points.count > 0 && std::all_of(points.points, points.points + points.count, risesAgain)) {
        meetsAfter = 0;
        placedA = a.placed;
        placedB = b.placed;
        near = nearest(placedA, placedB, near.normal, {}, &corners);
        points = contactPoints(placedA, placedB, near, farthestGap);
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
    contact.rollingLever = radius * rollingResistanceBetween(pieceA.material, pieceB.material);
    if (before) {
        contact.sinceSeconds = before->sinceSeconds;
        contact.stops = before->stops;
    }

    const Vec3 centreA = a.centre + a.velocity * meetsAfter, centreB = b.centre + b.velocity * meetsAfter;
    for (int i = 0; i < points.count; ++i) {
        const ContactPoint& point = points.points[i];
        Push push;
        push.feature = point.feature;
        push.armA = point.onA - centreA;
        push.armB = point.onB - centreB;
        const double opening = dot(contact.normal, b.velocity + cross(b.spin, push.armB) - a.velocity - cross(a.spin, push.armA));
        push.gap = point.gap - opening * meetsAfter;
        contact.touches |= push.gap + std::min(opening, 0.0) * seconds - falling <= touching;
        contact.pushes.add(push);
    }
    const double kSameSide = 0.7;
    if (before && dot(before->normal, contact.normal) > kSameSide) carryOver(*before, contact);
    return true;
}

std::vector<int> World::groupsThatTouch() const {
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
        const int above = hinge.above >= 0 ? hinges_[hinge.above].body : hinge.base;
        if (above >= 0 && bodies_[above].motion == Motion::Free) join(hinge.body, above);
    }
    for (int body = 0; body < bodyCount(); ++body) group[body] = leaderOf(body);
    return group;
}

void World::wakeWhatIsTouched() {
    const std::vector<int> group = groupsThatTouch();
    std::vector<bool> isAwake(bodies_.size(), false);
    for (int body = 0; body < bodyCount(); ++body) {
        // Only what moves wakes others. Else two things that nearly touch would keep each other awake for ever.
        const Body& found = bodies_[body];
        if (found.motion == Motion::Free && !found.isAsleep && found.stillSeconds == 0) isAwake[group[body]] = true;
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

int World::moveBodies(int part, std::vector<Look>& looks) {
    static const Spring spring = springInParts();
    thread_local std::vector<Mover> keptMovers;
    thread_local std::vector<Joint> keptJoints;
    thread_local std::vector<Row> keptRows;
    thread_local std::vector<Group> keptGroups;
    std::vector<Mover>& movers = keptMovers;
    std::vector<Joint>& joints = keptJoints;
    std::vector<Row>& rows = keptRows;
    std::vector<Group>& groups = keptGroups;
    joints.clear();
    rows.clear();
    groups.clear();
    movers.assign(bodies_.size(), {});
    for (size_t i = 0; i < bodies_.size(); ++i) {
        const Body& body = bodies_[i];
        Mover& mover = movers[i];
        mover.velocity = body.velocity;
        mover.spin = body.spin;
        mover.isFree = body.motion == Motion::Free && !body.isAsleep;
        if (!mover.isFree) continue;
        mover.inverseMass = body.inverseMass;
        mover.inverseInertia = inRoom(mat3Of(body.turn), body.inverseInertia);
        if (isInTree(body)) continue;
        mover.isSlender = isSlender(body) && dot(body.spin, body.spin) > 0;
        if (mover.isSlender) mover.along = mover.alongAtFirst = mat3Of(body.turn) * body.longAxis;
        mover.isRound = body.isRound;
    }
    std::vector<int> awake;
    for (int i = 0; i < hingeCount(); ++i) {
        if (movers[hinges_[i].body].isFree) awake.push_back(i);
    }
    std::vector<Linkage> linkages = linkagesOf(awake);
    for (Linkage& linkage : linkages) {
        for (int link = linkage.firstWithBody(); link < linkage.count(); ++link) {
            movers[linkage.bodyOf(link)].linkage = &linkage;
            movers[linkage.bodyOf(link)].link = link;
        }
    }
    bool anyCalm = false;
    for (size_t i = 0; i < contacts_.size(); ++i) {
        const Contact& contact = contacts_[i];
        const Mover& a = movers[contact.bodyA];
        const Mover& b = movers[contact.bodyB];
        if (!a.isFree && !b.isFree) continue;
        Joint& joint = joints.emplace_back();
        joint.a = contact.bodyA;
        joint.b = contact.bodyB;
        joint.contact = static_cast<int>(i);
        joint.first = static_cast<int>(rows.size());
        joint.count = contact.pushes.count;
        joint.normal = contact.normal;
        joint.across1 = normalize(cross(joint.normal, std::fabs(joint.normal.x) < 0.6 ? Vec3{1, 0, 0} : Vec3{0, 1, 0}));
        joint.across2 = cross(joint.normal, joint.across1);
        joint.friction = contact.friction;
        joint.restitution = contact.restitution;
        joint.rollingLever = contact.rollingLever;
        joint.isOnEdge = contact.isOnEdge;
        joint.isLinked = a.linkage || b.linkage;
        const int inWay = inWayOfArmOnPath(joint.a, joint.b);
        const bool isStuck = inWay >= 0 && bodies_[treeOf(inWay)].motion == Motion::Still;
        const bool isWedged = !wedged_.empty() && std::count(wedged_.begin(), wedged_.end(), std::pair<int, int>(std::minmax({joint.a, joint.b}))) > 0;
        if (isStuck || givesWay(bodies_[joint.a]) || givesWay(bodies_[joint.b])) joint.mostPushed = kMostOfAnArm * kPartSeconds;
        if (isWedged) joint.mostPushed = kMostOfWedged * kPartSeconds;
        if (joint.rollingLever > 0) joint.rolled = contact.rolled;
        const double speed = length(a.velocity - b.velocity) + length(a.spin) * bodies_[joint.a].reach +
                             length(b.spin) * bodies_[joint.b].reach;
        joint.mayHit = speed > kSlowestBounce / 2;
        joint.isCalm = joint.isLinked && !joint.mayHit && length(a.velocity) + length(b.velocity) < kSlowestBounce / 2;
        anyCalm |= joint.isCalm;
        for (int k = 0; k < contact.pushes.count; ++k) {
            const Push& push = contact.pushes[k];
            Row& row = rows.emplace_back();
            row.firstArmA = push.armA;
            row.firstArmB = push.armB;
            row.firstGap = push.gap;
            row.pushed = push.pushed;
            row.rubbed1 = dot(push.rubbed, joint.across1);
            row.rubbed2 = dot(push.rubbed, joint.across2);
        }
        if (!joint.isLinked) prepare(joint, &rows[joint.first], a, b);
        movers[joint.a].isNear = movers[joint.b].isNear = true;
    }

    if (anyCalm) {
        std::vector<int> heaps(bodies_.size());
        std::iota(heaps.begin(), heaps.end(), 0);
        const auto heapOf = [&](int body) {
            while (heaps[body] != body) body = heaps[body] = heaps[heaps[body]];
            return body;
        };
        for (const Joint& joint : joints) {
            if (movers[joint.a].isFree && movers[joint.b].isFree) heaps[heapOf(joint.a)] = heapOf(joint.b);
        }
        std::vector<bool> isShaken(bodies_.size());
        for (const Joint& joint : joints) {
            if (joint.mayHit) isShaken[heapOf(movers[joint.a].isFree ? joint.a : joint.b)] = true;
        }
        for (Joint& joint : joints) {
            joint.isCalm = joint.isCalm && !isShaken[heapOf(movers[joint.a].isFree ? joint.a : joint.b)];
        }
    }

    // They are in order already unless a body has several pieces.
    const auto comesFirst = [](const Joint& x, const Joint& y) { return x.a != y.a ? x.a < y.a : x.b < y.b; };
    if (!std::is_sorted(joints.begin(), joints.end(), comesFirst)) std::stable_sort(joints.begin(), joints.end(), comesFirst);
    for (Joint& joint : joints) {
        const bool isSame = !groups.empty() && groups.back().first->a == joint.a && groups.back().first->b == joint.b;
        if (isSame) ++groups.back().last;
        if (isSame) continue;
        const double smallestSide = std::min(bodies_[joint.a].smallestSide, bodies_[joint.b].smallestSide);
        const double fine = kFineRound * allowedDepth(smallestSide) / kPartSeconds;
        groups.push_back({&joint, &joint + 1, rows.data(), movers[joint.a], movers[joint.b], fine, -1, -1});
    }

    const auto isMuchLighter = [&](int body, int other) {
        return movers[body].isFree && movers[other].isFree && movers[body].inverseMass > kAlikeMasses * movers[other].inverseMass;
    };
    std::vector<bool> isSqueezed(bodies_.size());
    for (const Group& group : groups) {
        const int a = group.first->a, b = group.first->b;
        if (group.isLinked()) continue;
        if (isMuchLighter(a, b)) isSqueezed[a] = true;
        if (isMuchLighter(b, a)) isSqueezed[b] = true;
    }

    // What an arm squeezes comes nearer in each part again, because the arm is heavy and driven. That is no blow that is over.
    std::vector<bool> isHeld(bodies_.size());
    for (const Joint& joint : joints) {
        if (!joint.isLinked) continue;
        for (int body : {joint.a, joint.b}) isHeld[body] = isHeld[body] || movers[body].isFree;
    }

    // Again after each change of what the motors of a tree do, as a push on it then has another effect.
    const auto settle = [&](auto&& changes) {
        std::vector<const Linkage*> others;
        for (Linkage& linkage : linkages) {
            if (changes(linkage)) others.push_back(&linkage);
        }
        const auto isOther = [&](const Mover& mover) {
            return mover.linkage && std::find(others.begin(), others.end(), mover.linkage) != others.end();
        };
        for (Joint& joint : joints) {
            Mover &a = movers[joint.a], &b = movers[joint.b];
            if (isOther(a) || isOther(b)) prepare(joint, &rows[joint.first], a, b);
        }
    };

    std::vector<Before> partBefore(movers.size());
    std::vector<char> isFast(movers.size());
    std::vector<int> places(movers.size(), -1);
    std::vector<const Group*> hits, strong;
    std::vector<Bouncing> bouncing;
    std::vector<double> gains;
    hits.reserve(groups.size());
    strong.reserve(groups.size());
    bouncing.reserve(movers.size());
    gains.reserve(movers.size());
    const auto twiceTurning = [](const Body& body, const Mat3& axes, Vec3 spin, Vec3 other) {
        const Vec3 own = intoAxesOf(axes, spin), ownOther = intoAxesOf(axes, other);
        return body.inertia.x * own.x * ownOther.x + body.inertia.y * own.y * ownOther.y + body.inertia.z * own.z * ownOther.z;
    };
    const auto twiceMoving = [&](const Body& body, const Quat& turn, Vec3 velocity, Vec3 spin) {
        const double along = body.mass * dot(velocity, velocity);
        return along + (body.turnsAlike ? body.inertia.x * dot(spin, spin) : twiceTurning(body, mat3Of(turn), spin, spin));
    };
    const auto keepEnergyOf = [&](size_t first) {
        const auto forEach = [&](auto&& act) {
            for (size_t i = first; i < bouncing.size(); ++i) {
                if (bouncing[i].leader == static_cast<int>(first)) act(bouncing[i], bodies_[bouncing[i].body], movers[bouncing[i].body]);
            }
        };
        double before = 0, pressed = 0, mixed = 0, gained = 0;
        forEach([&](const Bouncing& then, const Body& body, const Mover& mover) {
            const Before& began = partBefore[then.body];
            const Vec3 faster = mover.velocity - then.velocity, spun = mover.spin - then.spin;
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
        forEach([&](const Bouncing& then, const Body& body, Mover& mover) {
            mover.velocity = then.velocity + (mover.velocity - then.velocity) * share;
            mover.spin = then.spin + (mover.spin - then.spin) * share;
            mass += body.mass;
            momentum = momentum + mover.velocity * body.mass;
            along += body.mass * dot(mover.velocity, mover.velocity);
            turning += twiceTurning(body, mat3Of(body.turn), mover.spin, mover.spin);
        });
        if (root >= 0 && share > 0) return;
        const Vec3 together = momentum * (1 / mass);
        const double shared = mass * dot(together, together), own = along + turning - shared;
        const double kept = own > 0 ? std::sqrt(std::clamp((before - shared) / own, 0.0, 1.0)) : 1;
        forEach([&](const Bouncing&, const Body&, Mover& mover) {
            mover.velocity = together + (mover.velocity - together) * kept;
            mover.spin = mover.spin * kept;
        });
    };
    const auto keepEnergy = [&] {
        gains.assign(bouncing.size(), 0);
        for (const Bouncing& each : bouncing) {
            if (bouncing[each.leader].isDriven) continue;
            const Body& body = bodies_[each.body];
            const Mover& mover = movers[each.body];
            const Before& began = partBefore[each.body];
            const auto [least, most] = std::minmax({body.inertia.x, body.inertia.y, body.inertia.z});
            gains[each.leader] += body.mass * (dot(mover.velocity, mover.velocity) - dot(began.velocity, began.velocity)) +
                                  most * dot(mover.spin, mover.spin) - least * dot(began.spin, began.spin);
        }
        const bool mayGain = std::any_of(gains.begin(), gains.end(), [](double gain) { return gain > 0; });
        if (!mayGain) return;
        for (double& gain : gains) gain = gain > 0 ? 0 : -INFINITY;
        for (const Bouncing& each : bouncing) {
            if (bouncing[each.leader].isDriven || gains[each.leader] == -INFINITY) continue;
            const Body& body = bodies_[each.body];
            const Mover& mover = movers[each.body];
            const Before& began = partBefore[each.body];
            gains[each.leader] += twiceMoving(body, body.turn, mover.velocity, mover.spin) - twiceMoving(body, began.turn, began.velocity, began.spin);
        }
        for (size_t first = 0; first < bouncing.size(); ++first) {
            if (gains[first] > 0) keepEnergyOf(first);
        }
    };

    const auto keepEnergyOnHinges = [&] {
        strong.clear();
        for (const Group& group : groups) {
            if (isPushing(group)) strong.push_back(&group);
        }
        joinBouncing(strong, true, movers, places, bouncing);
        for (Linkage& linkage : linkages) {
            const bool isFree = !linkage.isDriven() && places[firstBodyOf(linkage)] < 0;
            if (isFree && (linkage.energyGained() > 0 || !linkage.isStopped())) linkage.takeBack(linkage.energyGained(), false);
        }
        for (size_t first = 0; first < bouncing.size(); ++first) {
            if (bouncing[first].isDriven || bouncing[first].leader != static_cast<int>(first)) continue;
            double gained = 0, mass = 0;
            Vec3 momentum;
            bool isHung = false;
            int things = 0;
            Linkage* row = nullptr;
            const auto forEach = [&](auto&& act) {
                for (size_t i = first; i < bouncing.size(); ++i) {
                    if (bouncing[i].leader == static_cast<int>(first)) act(bouncing[i].body, movers[bouncing[i].body]);
                }
            };
            const auto forEachBody = [&](auto&& act) {
                forEach([&](int body, Mover& mover) {
                    if (!mover.linkage) return act(bodies_[body], mover);
                    for (int link = mover.linkage->firstWithBody(); link < mover.linkage->count(); ++link) {
                        Mover& each = movers[mover.linkage->bodyOf(link)];
                        each.refresh();
                        act(bodies_[mover.linkage->bodyOf(link)], each);
                    }
                });
            };
            forEach([&](int body, Mover& mover) {
                ++things;
                if (mover.linkage) {
                    row = mover.linkage;
                    isHung |= !row->isLoose();
                    gained += row->energyGained();
                } else {
                    const Before& began = partBefore[body];
                    gained += (twiceMoving(bodies_[body], bodies_[body].turn, mover.velocity, mover.spin) -
                               twiceMoving(bodies_[body], began.turn, began.velocity, began.spin)) / 2;
                }
            });
            if (!row || gained <= 0) continue;
            if (things == 1) {
                row->takeBack(gained, row->isPushedFromOutside());
                continue;
            }
            forEachBody([&](const Body& body, const Mover& mover) { mass += body.mass, momentum = momentum + mover.velocity * body.mass; });
            const Vec3 together = isHung ? Vec3{} : momentum * (1 / mass);
            double twice = 0;
            forEachBody([&](const Body& body, const Mover& mover) { twice += twiceMoving(body, body.turn, mover.velocity - together, mover.spin); });
            const double kept = twice > 0 ? std::sqrt(std::max(1 - 2 * gained / twice, 0.0)) : 1;
            forEach([&](int, Mover& mover) {
                if (mover.linkage) return mover.linkage->slowDown(kept, together);
                mover.velocity = together + (mover.velocity - together) * kept;
                mover.spin = mover.spin * kept;
            });
        }
    };

    const bool hasUndriven = std::any_of(linkages.begin(), linkages.end(), [](const Linkage& linkage) { return !linkage.isDriven(); });
    const int firstPart = part;
    bool isLookDue = false;
    for (; !isLookDue && part < kParts; ++part) {
        for (Mover& mover : movers) {
            limitTwist(mover);
            mover.isPushed = false;
            if (mover.isFree && !mover.linkage) mover.velocity = mover.velocity + settings_.gravity * kPartSeconds;
        }
        feedMotors();
        for (size_t i = 0; i < movers.size(); ++i) {
            const Mover& mover = movers[i];
            isFast[i] = false;
            if (!mover.isFree || !mover.isNear || mover.linkage) continue;
            partBefore[i] = {mover.velocity, mover.spin, bodies_[i].turn};
            isFast[i] = dot(mover.spin, mover.spin) * kPartSeconds * kPartSeconds > kFarTurn * kFarTurn;
        }
        settle([](Linkage& linkage) { return linkage.begin(), true; });
        for (Joint& joint : joints) {
            if (!joint.mayHit) continue;
            movers[joint.a].showApproach();
            movers[joint.b].showApproach();
            for (int i = 0; i < joint.count; ++i) {
                Row& row = rows[joint.first + i];
                row.approach = joint.openingSpeed(row, movers[joint.a], movers[joint.b]);
            }
        }
        for (Joint& joint : joints) {
            Mover& a = movers[joint.a];
            Mover& b = movers[joint.b];
            a.turnBy(joint.rolled * -1, b);
            b.turnBy(joint.rolled, a);
            for (int i = 0; i < joint.count; ++i) {
                const Row& row = rows[joint.first + i];
                const Vec3 total =
                    joint.normal * row.pushed + joint.across1 * row.rubbed1 + joint.across2 * row.rubbed2;
                a.push(total, row.armA, -1, b);
                b.push(total, row.armB, 1, a);
            }
        }
        settle([](Linkage& linkage) { return linkage.settle(); });
        const double partBegan = part * kPartSeconds;
        // One that is squeezed is what makes this worth its time. Then all that disagree are solved again, not only what
        // touches that one: it is squeezed by what others push onto it.
        const auto solveUntilAllAgree = [&](bool pushesApart) {
            bool anyDisagree = std::any_of(groups.begin(), groups.end(), [&](const Group& group) {
                const bool isUneven = isSqueezed[group.first->a] || isSqueezed[group.first->b];
                return isUneven && !group.isLinked() && disagrees(group);
            });
            if (!anyDisagree) return;
            for (Group& group : groups) group.agreedA = group.agreedB = -1;
            for (int round = 1; anyDisagree && round < kMostRounds; ++round) {
                anyDisagree = false;
                for (Group& group : groups) {
                    if (!stillDisagrees(group)) continue;
                    solve(group, spring, pushesApart, partBegan);
                    anyDisagree = true;
                }
                for (Linkage& linkage : linkages) linkage.resist();
            }
        };
        for (const Group& group : groups) solve(group, spring, true, partBegan);
        solveUntilAllAgree(true);
        for (Linkage& linkage : linkages) {
            linkage.resist();
            bool isPushed = false;
            for (int link = linkage.firstWithBody(); link < linkage.count(); ++link) {
                isPushed |= movers[linkage.bodyOf(link)].isPushed;
            }
            linkage.move(isPushed);
            for (int link = linkage.firstWithBody(); link < linkage.count(); ++link) {
                Body& body = bodies_[linkage.bodyOf(link)];
                Mover& mover = movers[linkage.bodyOf(link)];
                const Pose there = linkage.pose(link);
                mover.moved = mover.moved + there.position - body.position;
                mover.turned = mover.turned + wayBetween(body.turn, there.turn);
                body.position = there.position;
                body.turn = there.turn;
            }
        }
        for (size_t i = 0; i < movers.size(); ++i) {
            Mover& mover = movers[i];
            Body& body = bodies_[i];
            if ((!mover.isFree && body.motion != Motion::OnPath) || mover.linkage) continue;
            Vec3 way = mover.velocity * kPartSeconds;
            // The speed at the end of the part is a little more than on the way, for a thing that falls freely.
            if (mover.isFree && !mover.isPushed) way = way - settings_.gravity * (kPartSeconds * kPartSeconds / 2);
            mover.moved = mover.moved + way;
            body.position = body.position + way;
            if (mover.isFree && !body.turnsAlike && dot(mover.spin, mover.spin) > 1e-4) {
                const Vec3 angularMomentum = inRoom(mat3Of(body.turn), body.inertia) * mover.spin;
                const Quat turned = turnedFreely(body.turn, angularMomentum, body.inverseInertia, kPartSeconds);
                mover.turned = mover.turned + wayBetween(body.turn, turned);
                body.turn = turned;
                mover.spin = inRoom(mat3Of(body.turn), body.inverseInertia) * angularMomentum;
            } else {
                mover.turned = mover.turned + mover.spin * kPartSeconds;
                body.turn = normalized(turnAlong(mover.spin * kPartSeconds) * body.turn);
            }
            if (!mover.isSlender) continue;
            const Mat3 turn = mat3Of(body.turn);
            mover.inverseInertia = inRoom(turn, body.inverseInertia);
            const Vec3 across = cross(mover.alongAtFirst, mover.along = turn * body.longAxis);
            mover.swung = mat3Of(normalized({1 + dot(mover.alongAtFirst, mover.along), across.x, across.y, across.z}));
        }
        // A long thin body spins about its length for next to nothing. With the arms and axes from the start of the step
        // a push across it would seem to do that a little too, and soon it would spin like mad.
        for (Joint& joint : joints) {
            if (movers[joint.a].isSlender || movers[joint.b].isSlender) {
                prepare(joint, &rows[joint.first], movers[joint.a], movers[joint.b]);
            }
        }
        settle([](Linkage& linkage) { return linkage.settle(); });
        for (int round = 0; round < kQuietRounds; ++round) {
            for (const Group& group : groups) solve(group, spring, false, partBegan);
            for (Linkage& linkage : linkages) linkage.resist();
        }
        solveUntilAllAgree(false);

        hits.clear();
        strong.clear();
        for (const Group& group : groups) {
            if (isHit(group)) {
                hits.push_back(&group);
                continue;
            }
            if (!isFast[group.first->a] && !isFast[group.first->b]) continue;
            if ((group.a.isPushed && group.b.isPushed) || isPushing(group)) strong.push_back(&group);
        }
        strong.insert(strong.begin(), hits.begin(), hits.end());
        joinBouncing(strong, false, movers, places, bouncing);
        const int kBounceRounds = 8;
        bool changes = true;
        for (int round = 0; changes && round < kBounceRounds; ++round) {
            changes = false;
            for (const Group* group : hits) changes |= bounce(*group);
            for (Linkage& linkage : linkages) linkage.resist();
        }
        keepEnergy();
        for (Linkage& linkage : linkages) linkage.end(!hits.empty());
        if (hasUndriven) keepEnergyOnHinges();
        // A blow is over at once and must not be there again in the next part.
        for (const Group* group : hits) {
            if (isHeld[group->first->a] || isHeld[group->first->b]) continue;
            for (const Joint& joint : *group) {
                for (int i = 0; i < joint.count; ++i) {
                    Row& row = rows[joint.first + i];
                    if (isHit(row)) row.pushed = row.rubbed1 = row.rubbed2 = 0;
                }
            }
        }

        // The points where something touches move as if on a straight line. On a circle they are off it by half the angle's
        // square, times the radius. Before that shows, in the next part, another corner may be the lowest.
        const double kOffTheLine = 0.1;  // Of the allowed depth.
        for (size_t i = 0; i < bodies_.size(); ++i) {
            const Mover& mover = movers[i];
            if (!mover.isFree || !mover.isNear || mover.linkage || bodies_[i].turnsAlike) continue;
            const double turning = length(mover.spin) * kPartSeconds;
            looks[i].turned += turning;
            const double angle = looks[i].turned + turning;
            looks[i].isDue = bodies_[i].reach * angle * angle / 2 > kOffTheLine * allowedDepth(bodies_[i].smallestSide);
            isLookDue |= looks[i].isDue;
        }
    }
    if (isLookDue) {
        for (size_t i = 0; i < bodies_.size(); ++i) {
            // How far a long thin one has swung is only known since here.
            looks[i].isDue = looks[i].isDue || movers[i].isSlender;
            looks[i].way += length(movers[i].moved) + length(movers[i].turned) * bodies_[i].reach;
        }
    }

    for (size_t i = 0; i < bodies_.size(); ++i) {
        if (!movers[i].isFree) continue;
        movers[i].refresh();
        limitTwist(movers[i]);
        bodies_[i].velocity = movers[i].velocity;
        bodies_[i].spin = movers[i].spin;
    }
    for (const Joint& joint : joints) {
        Contact& contact = contacts_[joint.contact];
        contact.rolled = joint.rolled;
        bool isNear = false;
        for (int k = 0; k < joint.count; ++k) {
            const Row& row = rows[joint.first + k];
            Push& push = contact.pushes[k];
            push.gap = joint.gapNow(row, movers[joint.a], movers[joint.b]);
            push.pushed = row.pushed;
            push.rubbed = joint.across1 * row.rubbed1 + joint.across2 * row.rubbed2;
            isNear |= push.gap <= touchingGap(*pieces_[contact.pieceA].shape, *pieces_[contact.pieceB].shape);
        }
        contact.presses = joint.pressesFrom >= 0 || (firstPart > 0 && contact.presses);
        contact.touches = contact.presses || isNear;
        if (!contact.touches) contact.sinceSeconds = -1;
        if (contact.presses && contact.sinceSeconds < 0) contact.sinceSeconds = seconds() + joint.pressesFrom;
    }
    return part;
}

// A thing that bounced or was pushed in this step may be past something that was not in its way before.
void World::stopAtWhatWasMissed(std::vector<NearPair>& pairs, const std::vector<double>& waysAhead) {
    // How each body went in this step, as if steadily.
    struct Went {
        Mat3 turnBefore;
        Vec3 way, turned;
    };
    const auto wentNow = [&](const Body& body) {
        return Went{mat3Of(body.turnBefore), body.position - body.positionBefore, wayBetween(body.turnBefore, body.turn)};
    };
    std::vector<Went> went;
    went.reserve(bodies_.size());
    // No point of a body went farther than this.
    std::vector<double> way(bodies_.size());
    for (size_t i = 0; i < bodies_.size(); ++i) {
        const Body& body = bodies_[i];
        went.push_back(wentNow(body));
        if (isMoving(body)) way[i] = length(went[i].way) + length(went[i].turned) * body.reach;
    }
    const auto canBeStopped = [&](int body) { return bodies_[body].motion == Motion::Free && !isInTree(bodies_[body]); };
    // One that was hit may meet things that were not even near it as the step began.
    std::vector<bool> isAstray(bodies_.size());
    bool isAnyAstray = false;
    for (size_t i = 0; i < bodies_.size(); ++i) {
        isAstray[i] = canBeStopped(static_cast<int>(i)) && way[i] > std::max(waysAhead[i], allowedDepth(bodies_[i].smallestSide));
        isAnyAstray |= isAstray[i];
    }
    if (isAnyAstray) {
        const auto comesFirst = [](const NearPair& a, const NearPair& b) { return a.pair < b.pair; };
        const auto count = static_cast<long>(pairs.size());
        for (const NearPair& near : pairsThatAreNear(movingPieces())) {
            if (!isAstray[pieces_[near.pair >> 32].body] && !isAstray[pieces_[near.pair & 0xffffffffu].body]) continue;
            if (!std::binary_search(pairs.begin(), pairs.begin() + count, near, comesFirst)) pairs.push_back(near);
        }
        std::inplace_merge(pairs.begin(), pairs.begin() + count, pairs.end(), comesFirst);
    }
    const auto yields = [&](int body) {
        if (!isInTree(bodies_[body])) return false;
        const int tree = treeOf(body);
        return bodies_[tree].motion != Motion::OnPath && std::none_of(hinges_.begin(), hinges_.end(), [&](const Hinge& hinge) {
            return hinge.isOnPath && treeOf(hinge.body) == tree;
        });
    };
    const auto putTreeBack = [&](int tree, double share, bool isStuck) {
        Body& base = bodies_[tree];
        std::vector<int> own;
        for (int i = 0; i < hingeCount(); ++i) {
            if (treeOf(hinges_[i].body) == tree) own.push_back(i);
        }
        std::vector<double> had;
        for (const Linkage& linkage : linkagesOf(own)) had.push_back(linkage.isDriven() ? 0 : linkage.energy());
        if (base.motion == Motion::Free) {
            const Pose there = between({base.positionBefore, base.turnBefore}, {base.position, base.turn}, share);
            base.position = there.position;
            base.turn = there.turn;
            went[tree] = wentNow(base);
        }
        for (int i : own) {
            hinges_[i].angle = hinges_[i].angleBefore + (hinges_[i].angle - hinges_[i].angleBefore) * share;
            if (isStuck) hinges_[i].speed *= share;
        }
        std::vector<Linkage> linkages = linkagesOf(own);
        for (size_t i = 0; i < linkages.size(); ++i) {
            const double gained = linkages[i].isDriven() ? 0 : linkages[i].energy() - had[i];
            if (gained <= 0) continue;
            linkages[i].takeBack(gained, true);
            if (!linkages[i].isLoose()) continue;
            const Twist twist = linkages[i].twist(linkages[i].firstWithBody());
            base.velocity = twist.velocity;
            base.spin = twist.spin;
        }
        std::vector<Pose> before;
        for (int hinge : own) before.push_back({bodies_[hinges_[hinge].body].positionBefore, bodies_[hinges_[hinge].body].turnBefore});
        placeOnHinges(own);
        for (size_t i = 0; i < own.size(); ++i) {
            Body& body = bodies_[hinges_[own[i]].body];
            body.positionBefore = before[i].position;
            body.turnBefore = before[i].turn;
            went[&body - bodies_.data()] = wentNow(body);
        }
    };
    const auto wentFar = [&](int body, bool isKnown, bool mayYield) {
        const double smallestSide = bodies_[body].smallestSide;
        return (canBeStopped(body) || (mayYield && yields(body))) && way[body] > (isKnown ? 0.2 * smallestSide : allowedDepth(smallestSide));
    };
    const auto wayOf = [&](const PlacedPiece& piece) {
        const Vec3 before = bodies_[piece.body].positionBefore;
        const auto& [turn, wayOfBody, turned] = went[piece.body];
        return Moving{{piece.shape.get(), before + turn * piece.position, turn * piece.turn}, before,
                      wayOfBody * kStepsPerSecond, turned * kStepsPerSecond};
    };
    const auto mayHavePassed = [&](const PlacedPiece& pieceA, const PlacedPiece& pieceB) {
        const double least = std::min(pieceA.shape->smallestSide, pieceB.shape->smallestSide);
        if (way[pieceA.body] + way[pieceB.body] <= least) return false;
        double ways = 0;
        for (int number : {pieceA.body, pieceB.body}) {
            const Body& body = bodies_[number];
            const Vec3 turned = went[number].turned;
            const double about = isSlender(body) ? dot(turned, went[number].turnBefore * body.longAxis) : 0;
            ways += length(went[number].way) + std::sqrt(std::max(dot(turned, turned) - about * about, 0.0)) * body.reach;
        }
        return ways > least;
    };
    for (const auto& [pair, gap, waysThen, hasParted, partedAlong] : pairs) {
        const PlacedPiece& pieceA = pieces_[pair >> 32];
        const PlacedPiece& pieceB = pieces_[pair & 0xffffffffu];
        const double ways = way[pieceA.body] + way[pieceB.body];
        if (gap - waysThen > ways || (gap > ways && !mayHavePassed(pieceA, pieceB))) continue;
        Body& bodyA = bodies_[pieceA.body];
        Body& bodyB = bodies_[pieceB.body];
        const auto known = std::lower_bound(contacts_.begin(), contacts_.end(), pair,
                                            [](const Contact& contact, uint64_t wanted) { return contact.pair < wanted; });
        const bool isKnown = known != contacts_.end() && known->pair == pair;
        const bool mayYield = !isInTree(bodyA) || !isInTree(bodyB);
        if (!wentFar(pieceA.body, isKnown, mayYield) && !wentFar(pieceB.body, isKnown, mayYield)) continue;
        const Moving a = wayOf(pieceA), b = wayOf(pieceB);
        std::optional<double> time;
        if (!isKnown && !hasParted) {
            time = timeUntilNearer(a, b, -touchingGap(*pieceA.shape, *pieceB.shape), kStepSeconds, nullptr);
        } else if (mayYield && (!isLed(bodyA) || yields(pieceA.body)) && (!isLed(bodyB) || yields(pieceB.body))) {
            const int kMostStops = 8;  // In a row, or it could hang there for ever.
            const Vec3 along = isKnown ? known->normal : partedAlong;
            const double deep = allowedDepth(std::min(pieceA.shape->smallestSide, pieceB.shape->smallestSide));
            const bool endsApart = gapAlong(moving(pieceA).placed, moving(pieceB).placed, along) > -deep;
            if (isKnown && !endsApart && known->stops < kMostStops) time = timeUntilDeep(a, b, along);
            if (isKnown) known->stops = time ? known->stops + 1 : 0;
            if (!time && mayHavePassed(pieceA, pieceB) && !(endsApart && gapAlong(a.placed, b.placed, along) > -deep)) {
                time = timeUntilPassing(a, b);
            }
        }
        if (!time) continue;
        for (int body : {pieceA.body, pieceB.body}) {
            if (mayYield && yields(body)) putTreeBack(treeOf(body), *time * kStepsPerSecond, isKnown && known->stops > 1);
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
            went[body - bodies_.data()] = wentNow(*body);
        }
    }
}

void World::letSleep() {
    const std::vector<int> group = groupsThatTouch();
    std::vector<double> least(bodies_.size(), 1e300);
    for (int i = 0; i < bodyCount(); ++i) {
        Body& body = bodies_[i];
        if (body.motion != Motion::Free) continue;
        const double fastest = length(body.velocity) + length(body.spin) * body.reach;
        body.stillSeconds = fastest < kStillSpeed ? body.stillSeconds + kStepSeconds : 0;
        least[group[i]] = std::min(least[group[i]], body.stillSeconds);
    }
    for (int i = 0; i < bodyCount(); ++i) {
        Body& body = bodies_[i];
        if (body.motion != Motion::Free || body.isAsleep || least[group[i]] < kStillSecondsUntilAsleep) continue;
        body.isAsleep = true;
        body.velocity = body.spin = {};
        if (body.hinge >= 0) hinges_[body.hinge].speed = 0;
    }
}

void Playback::advance(double seconds, const std::function<void(World&)>& beforeStep) {
    const double kRounding = 1e-6;  // Of a step. Sums of frame times are never exact.
    shownShare_ += seconds * World::kStepsPerSecond;
    while (shownShare_ > 1 + kRounding) {
        if (beforeStep) beforeStep(world_);
        world_.step();
        shownShare_ -= 1;
    }
    if (shownShare_ > 1 - kRounding) shownShare_ = 1;
}

Pose Playback::shownPose(int body) const {
    return between(world_.poseBefore(body), world_.pose(body), shownShare_);
}

double Playback::shownAngle(int hinge) const {
    const double before = world_.angleBefore(hinge);
    return before + (world_.angle(hinge) - before) * shownShare_;
}

}
