#include "loose_scene_tests.h"

#include <cstring>

#include "app/scene_physics.h"
#include "scene_with_arm.h"

namespace {
const double kPictureSeconds = 1.0 / 60, kTellsUntilItsEndDegrees = 1.76;
const int kArmId = 1, kOtherArmId = 3;
const Pose kRaisedInBalance{0, -26.5, -75, -1.8, 0, 0.3};
const Pose kReachingAhead{0, -6.5, -75, -1.8, 0, 0.3};
const Pose kReachingAside{90, -6.5, -75, -1.8, 0, 0.3};
const Pose kReachingToOtherSide{-90, -6.5, -75, -1.8, 0, 0.3};
const Pose kLowOverTable{0, 23.5, 10, 63.2, 0, 0.3};
const Pose kStretchedTooFar{0, 78.5, -60, 3.2, 0, 0.3};

struct LooseArmOnSmallSlab : SceneWithArm {
    LooseArmOnSmallSlab() : SceneWithArm(false) { layout = onSmallSlab(layout); }
};

const SceneWithArm& startScene() {
    static const LooseArmOnSmallSlab scene;
    return scene;
}

std::vector<double> folded() { return modelJointsFor(startScene().arm, kFoldedPose); }

Part anotherArm(const std::vector<double>& joints, double x, double y, double up) {
    Part other = *startScene().layout.arm();
    other.id = kOtherArmId;
    other.name = "SO-101-2";
    other.followsArm = false;
    other.joints = joints;
    other.xMetres = x;
    other.yMetres = y;
    other.upMetres = up;
    return other;
}

Mat4 placeIn(const SceneLayout& layout, int id) { return worldFromPart(*layout.find(id), layout.floorZ); }
Vec3 middleOf(const Mat4& place) { return transformPoint(place, {}); }

double movedMetres(const ScenePhysics& physics, const SceneLayout& layout, int id) {
    return length(middleOf(physics.moved().at(id)) - middleOf(placeIn(layout, id)));
}

double leaningDegrees(const ScenePhysics& physics, const SceneLayout& layout, int id) {
    const Mat4 now = physics.moved().at(id), placed = placeIn(layout, id);
    double cosine = 0;
    for (int axis = 0; axis < 3; ++axis) cosine += now.at(2, axis) * placed.at(2, axis);
    return std::acos(std::clamp(cosine, -1.0, 1.0)) / kRadiansPerDegree;
}

double degreesApart(const std::vector<double>& a, const std::vector<double>& b) {
    double most = 0;
    for (size_t i = 0; i < a.size(); ++i) most = std::max(most, std::fabs(a[i] - b[i]) / kRadiansPerDegree);
    return most;
}

bool isSame(const Mat4& a, const Mat4& b) { return std::memcmp(a.m, b.m, sizeof a.m) == 0; }
bool isSame(const std::vector<double>& a, const std::vector<double>& b) {
    return a.size() == b.size() && std::memcmp(a.data(), b.data(), a.size() * sizeof(double)) == 0;
}

void letTimePass(ScenePhysics& physics, double seconds) {
    for (long picture = std::lround(seconds / kPictureSeconds); picture > 0; --picture) {
        physics.letTimePass(kPictureSeconds);
    }
}

std::vector<double> between(const std::vector<double>& from, const std::vector<double>& to, double share) {
    std::vector<double> joints = from;
    for (size_t i = 0; i < joints.size(); ++i) joints[i] += (to[i] - from[i]) * share;
    return joints;
}

void lead(ScenePhysics& physics, const std::vector<double>& from, const std::vector<double>& to, double seconds) {
    const long pictures = std::lround(seconds / kPictureSeconds);
    for (long i = 1; i <= pictures; ++i) {
        const double share = (1 - std::cos(M_PI * i / pictures)) / 2;
        physics.leadArm({between(from, to, share), false});
        physics.letTimePass(kPictureSeconds);
    }
}

void testStanding() {
    test("loose scene: an SO-101 that nobody anchored stands where it was placed and comes to rest, and Reset puts it back");
    const SceneLayout& layout = startScene().layout;
    const SceneLayout before = layout;
    const std::vector<double> standing = startScene().joints(kRaisedInBalance);
    ScenePhysics loose;
    loose.leadArm({standing, false});
    loose.play(layout);
    letTimePass(loose, 3);
    CHECK_MSG(movedMetres(loose, layout, kArmId) < 0.0005, number(movedMetres(loose, layout, kArmId)));
    const Mat4 atRest = loose.moved().at(kArmId);
    const std::vector<double> joints = *loose.armJoints();
    for (int i = 0; i < 60; ++i) {
        loose.letTimePass(0.0123);
        CHECK(isSame(loose.moved().at(kArmId), atRest) && isSame(*loose.armJoints(), joints));
    }
    CHECK(loose.tippedOver().empty());
    loose.reset();
    CHECK(loose.moved().empty() && loose.robotJoints().empty() && !loose.armJoints() && layout == before);

    test("loose scene: one that is anchored stays where it was placed, and its joints sag as those of a loose one");
    SceneLayout held = layout;
    held.parts[0].isAnchored = true;
    ScenePhysics anchored;
    anchored.leadArm({standing, false});
    anchored.play(held);
    letTimePass(anchored, 3);
    CHECK(anchored.moved().empty());
    CHECK_MSG(degreesApart(*anchored.armJoints(), joints) < 0.01, number(degreesApart(*anchored.armJoints(), joints)));

    test("loose scene: a loose SO-101 in the air falls onto its feet, and an anchored one hangs there");
    for (const bool isAnchored : {false, true}) {
        SceneLayout lifted = layout;
        lifted.parts[0].upMetres += 0.02;
        lifted.parts[0].isAnchored = isAnchored;
        ScenePhysics physics;
        physics.leadArm({folded(), false});
        physics.play(lifted);
        letTimePass(physics, 3);
        if (isAnchored) CHECK(physics.moved().empty());
        if (!isAnchored) {
            CHECK_MSG(movedMetres(physics, layout, kArmId) < 0.003, number(movedMetres(physics, layout, kArmId)));
        }
    }
}

void testFoldedStaysWhereItIs() {
    test("loose scene: a folded SO-101 that nobody anchored does not shift when it is let go");
    const SceneLayout& layout = startScene().layout;
    ScenePhysics physics;
    physics.leadArm({folded(), true});
    physics.play(layout);
    letTimePass(physics, 0.5);
    physics.leadArm({folded(), false});
    letTimePass(physics, 2);
    CHECK_MSG(movedMetres(physics, layout, kArmId) < 0.0005, number(movedMetres(physics, layout, kArmId)) + " m");
    CHECK_MSG(degreesApart(*physics.armJoints(), folded()) < kTellsUntilItsEndDegrees, number(degreesApart(*physics.armJoints(), folded())) + " degrees");
}

void testOthers() {
    test("loose scene: an SO-101 that does not follow the arm is a whole one too, whose motors hold the pose it was placed in");
    const std::vector<double> standing = startScene().joints(kRaisedInBalance);
    for (const bool isAnchored : {true, false}) {
        SceneLayout layout = startScene().layout;
        layout.parts.push_back(anotherArm(standing, 0, -0.5, 0));
        layout.parts.back().isAnchored = isAnchored;
        ScenePhysics physics;
        physics.leadArm({folded(), false});
        physics.play(layout);
        CHECK(physics.robotJoints().size() == 1 && isSame(physics.robotJoints().at(kOtherArmId), standing));
        letTimePass(physics, 2);
        const double sag = degreesApart(physics.robotJoints().at(kOtherArmId), standing);
        CHECK_MSG(sag > 0.3 && sag < 3, number(sag));
        CHECK(physics.moved().count(kOtherArmId) == (isAnchored ? 0 : 1));
        if (!isAnchored) CHECK(movedMetres(physics, layout, kOtherArmId) < 0.0005);
    }

    test("loose scene: the arm pushes a loose SO-101 along, and an anchored one gives way only at its joints");
    const auto metresPushedBySweep = [&](bool isOtherAnchored) {
        SceneLayout layout = startScene().layout;
        layout.parts[0].isAnchored = true;
        layout.parts.push_back(anotherArm(folded(), 0.17, 0.2, layout.parts[0].upMetres));
        layout.parts.back().isAnchored = isOtherAnchored;
        Pose from = kLowOverTable, to = kLowOverTable;
        from[0] = 40;
        to[0] = -80;
        ScenePhysics physics;
        physics.leadArm({startScene().joints(from), false});
        physics.play(layout);
        lead(physics, startScene().joints(from), startScene().joints(to), 3);
        return physics.moved().count(kOtherArmId) ? movedMetres(physics, layout, kOtherArmId) : 0;
    };
    CHECK_MSG(metresPushedBySweep(false) > 0.02, number(metresPushedBySweep(false)));
    CHECK(metresPushedBySweep(true) == 0);
}

void testHeldByTheRealArm() {
    test("loose scene: while the lead is the real arm the base is where it was placed, also after it fell over and while paused");
    const SceneLayout& layout = startScene().layout;
    const std::vector<double> stretched = startScene().joints(kStretchedTooFar);
    ScenePhysics physics;
    physics.leadArm({stretched, true});
    physics.play(layout);
    letTimePass(physics, 3);
    CHECK(physics.moved().empty() && physics.tippedOver().empty());

    physics.leadArm({stretched, false});
    letTimePass(physics, 3);
    CHECK_MSG(leaningDegrees(physics, layout, kArmId) > 20, number(leaningDegrees(physics, layout, kArmId)));
    physics.pause();
    physics.leadArm({folded(), true});
    CHECK(physics.moved().empty());
    physics.play(layout);
    letTimePass(physics, 1);
    CHECK(physics.moved().empty() && degreesApart(*physics.armJoints(), folded()) < 1e-3);

    physics.leadArm({folded(), false});
    letTimePass(physics, 3);
    CHECK_MSG(movedMetres(physics, layout, kArmId) < 0.001, number(movedMetres(physics, layout, kArmId)));

    test("loose scene: another SO-101 stands by its own weight while the arm shows the real one");
    SceneLayout two = layout;
    two.parts.push_back(anotherArm(folded(), 0, -0.5, 0.05));
    ScenePhysics beside;
    beside.leadArm({folded(), true});
    beside.play(two);
    letTimePass(beside, 2);
    CHECK(beside.moved().size() == 1 &&
          middleOf(placeIn(two, kOtherArmId)).z - middleOf(beside.moved().at(kOtherArmId)).z > 0.045);
}

void testTippingOver() {
    test("loose scene: of an SO-101 that tips over one hears once, and of an anchored one nothing");
    SceneLayout layout = startScene().layout;
    const std::vector<double> stretched = startScene().joints(kStretchedTooFar);
    layout.parts.push_back(anotherArm(stretched, 0, -0.5, 0));
    layout.parts.push_back(anotherArm(stretched, 0, 0.6, 0));
    layout.parts.back().id = 4;
    layout.parts.back().isAnchored = true;
    ScenePhysics physics;
    physics.leadArm({folded(), false});
    physics.play(layout);
    letTimePass(physics, 2);
    CHECK(physics.tippedOver() == std::vector<int>{kOtherArmId});
    lead(physics, folded(), stretched, 2);
    letTimePass(physics, 2);
    CHECK(physics.tippedOver() == (std::vector<int>{kOtherArmId, kArmId}));
    physics.reset();
    CHECK(physics.tippedOver().empty());

    test("loose scene: one that was placed lying on its side has not tipped over, nor has one that turned as it stood");
    SceneLayout lying = startScene().layout;
    lying.parts[0].isAnchored = true;
    lying.parts.push_back(anotherArm(folded(), 0, -0.5, 0));
    lying.parts.back().turnDegrees = {90, 0, 30};
    ScenePhysics onItsSide;
    onItsSide.leadArm({folded(), false});
    onItsSide.play(lying);
    letTimePass(onItsSide, 3);
    CHECK_MSG(onItsSide.tippedOver().empty(), number(leaningDegrees(onItsSide, lying, kOtherArmId)));

    test("loose scene: one that was placed askew in the air and comes down on its feet has not tipped over");
    SceneLayout askew = startScene().layout;
    askew.parts[0].upMetres += 0.05;
    askew.parts[0].turnDegrees.x = 15;
    ScenePhysics onItsFeet;
    onItsFeet.leadArm({folded(), false});
    onItsFeet.play(askew);
    letTimePass(onItsFeet, 3);
    CHECK_MSG(onItsFeet.tippedOver().empty() && leaningDegrees(onItsFeet, askew, kArmId) > 14,
              number(leaningDegrees(onItsFeet, askew, kArmId)));
}

struct MostMotion {
    double wentMetres = 0, degreesPerSecond = 0;
};

std::string textOf(const MostMotion& motion) {
    return "went " + number(motion.wentMetres) + " m, turned with " + number(motion.degreesPerSecond) + " degrees/s";
}

MostMotion mostMotionDuring(ScenePhysics& physics, const SceneLayout& layout, double seconds) {
    MostMotion most;
    std::vector<double> armBefore = *physics.armJoints(), otherBefore = physics.robotJoints().at(kOtherArmId);
    for (long i = std::lround(seconds / kPictureSeconds); i > 0; --i) {
        physics.letTimePass(kPictureSeconds);
        for (const int id : {kArmId, kOtherArmId}) {
            if (physics.moved().count(id)) {
                most.wentMetres = std::max(most.wentMetres, movedMetres(physics, layout, id));
            }
        }
        const std::vector<double> arm = *physics.armJoints(), other = physics.robotJoints().at(kOtherArmId);
        const double turned = std::max(degreesApart(arm, armBefore), degreesApart(other, otherBefore));
        most.degreesPerSecond = std::max(most.degreesPerSecond, turned / kPictureSeconds);
        armBefore = arm;
        otherBefore = other;
    }
    return most;
}

void testPastTheEnds() {
    test("loose scene: an SO-101 from an old world that stands past the ends of its joints goes back to them without a jump");
    const double kJumpDegreesPerSecond = 180;
    const std::vector<Joint>& ofModel = startScene().arm.robot.joints;
    for (const Pose& degrees : {Pose{0, 103, -60, 30, 0, 0.2}, Pose{0, -40, 102, 30, 0, 0.2}, Pose{0, -40, 60, -110, 0, 0.2}}) {
        SceneLayout layout = startScene().layout;
        layout.parts.push_back(anotherArm(startScene().joints(degrees), 0, 0.5, layout.parts[0].upMetres));
        ScenePhysics physics;
        physics.leadArm({folded(), false});
        physics.play(layout);
        const MostMotion motion = mostMotionDuring(physics, layout, 2);
        CHECK_MSG(motion.degreesPerSecond < kJumpDegreesPerSecond, textOf(motion));
        const std::vector<double> joints = physics.robotJoints().at(kOtherArmId);
        for (size_t i = 0; i < joints.size(); ++i) {
            if (ofModel[i].type != JointType::Revolute) continue;
            const Stops stops = stopsOf(ofModel[i]);
            const double past = std::max(stops.lowest - joints[i], joints[i] - stops.highest) / kRadiansPerDegree;
            CHECK_MSG(past < 0.3, ofModel[i].name + " stays " + number(past) + " degrees past its end");
        }
    }
}

void leadAsRealArm(ScenePhysics& physics, const std::vector<double>& from, const std::vector<double>& to,
                   double seconds) {
    const long pictures = std::lround(seconds / kPictureSeconds);
    for (long i = 1; i <= pictures; ++i) {
        physics.leadArm({between(from, to, static_cast<double>(i) / pictures), true});
        physics.letTimePass(kPictureSeconds);
    }
}

struct PosesOfSeed {
    int seed, first, count;
};

const PosesOfSeed kPoses[] = {{4100, 0, 100}, {4100, 348, 1}, {4300, 21, 1}, {2, 317, 1}, {2, 386, 1}, {1, 222, 1}};

std::vector<std::vector<double>> randomPosesOf(const PosesOfSeed& poses) {
    const std::vector<Joint>& ofModel = startScene().arm.robot.joints;
    std::vector<std::vector<double>> all;
    Random random(poses.seed);
    for (int pose = 0; pose < poses.first + poses.count; ++pose) {
        std::vector<double> joints(ofModel.size());
        for (size_t i = 0; i < joints.size(); ++i) {
            if (ofModel[i].type == JointType::Revolute) {
                joints[i] = random.between(0.9 * ofModel[i].lower, 0.9 * ofModel[i].upper);
            }
        }
        all.push_back(joints);
    }
    return {all.begin() + poses.first, all.end()};
}

double lowestPointOverFloor(const physics::World& world, const SceneLayout& layout) {
    double lowest = 1;
    for (int i = 1; i < world.pieceCount(); ++i) {
        lowest = std::min(lowest, world.placed(i).farthest({0, 0, -1}).z - layout.floorZ);
    }
    return lowest;
}

struct Fastest {
    double jointRadiansPerSecond = 0, baseMetresPerSecond = 0;
};

Fastest fastestDuring(physics::World& world, int base, double seconds) {
    Fastest fastest;
    for (long step = std::lround(seconds / physics::World::kStepSeconds); step > 0; --step) {
        world.step();
        fastest.baseMetresPerSecond = std::max(fastest.baseMetresPerSecond, FINITE(length(world.velocity(base))));
        for (int hinge = 0; hinge < world.hingeCount(); ++hinge) {
            FINITE(world.angle(hinge));
            fastest.jointRadiansPerSecond =
                std::max(fastest.jointRadiansPerSecond, FINITE(std::fabs(world.turningSpeed(hinge))));
        }
    }
    return fastest;
}

void testAnyPose() {
    test("loose scene: an arm that begins in any pose, also deep in the floor or in itself, is not thrown and keeps its numbers, anchored or loose");
    const double kSeconds = 1.5, kThrownRadiansPerSecond = 20, kReachMetres = 0.45;
    const double kFastestFallMetresPerSecond = std::sqrt(2 * 9.81 * kReachMetres);
    const std::vector<Joint>& ofModel = startScene().arm.robot.joints;
    const auto turningJoints = std::count_if(ofModel.begin(), ofModel.end(),
                                             [](const Joint& joint) { return joint.type == JointType::Revolute; });
    for (const bool isAnchored : {true, false}) {
        SceneLayout layout = startScene().layout;
        layout.parts.resize(1);
        layout.parts[0].isAnchored = isAnchored;
        layout.parts[0].upMetres = 0;
        int deepInFloor = 0;
        for (const PosesOfSeed& poses : kPoses) {
            int pose = poses.first;
            for (const std::vector<double>& joints : randomPosesOf(poses)) {
                SceneBodies bodies = bodiesOf(layout, joints);
                CHECK(bodies.world.hingeCount() == turningJoints);
                deepInFloor += lowestPointOverFloor(bodies.world, layout) < -0.03;
                const Fastest fastest =
                    fastestDuring(bodies.world, bodies.robots.at(kArmId).arm.inWorld().base, kSeconds);
                const std::string which = std::string(isAnchored ? "anchored" : "loose") + ", seed " +
                                          std::to_string(poses.seed) + ", arm " + std::to_string(pose++);
                CHECK_MSG(fastest.jointRadiansPerSecond < kThrownRadiansPerSecond,
                          which + ": a joint turned at " + number(fastest.jointRadiansPerSecond) + " radians/s");
                CHECK_MSG(fastest.baseMetresPerSecond < kFastestFallMetresPerSecond,
                          which + ": its base went at " + number(fastest.baseMetresPerSecond) +
                              " m/s, faster than it can fall");
            }
        }
        CHECK_MSG(deepInFloor > 20, std::to_string(deepInFloor) + " began over 3 cm deep in the floor");
    }
}

void testInsideEachOther() {
    test("loose scene: SO-101s that are inside each other when physics begins come apart calmly");
    for (const double off : {0.0, 0.03, 0.08}) {
        SceneLayout layout = startScene().layout;
        layout.parts.push_back(anotherArm(startScene().joints(kLowOverTable), off, off / 2, layout.parts[0].upMetres));
        ScenePhysics physics;
        physics.leadArm({startScene().joints(kLowOverTable), false});
        physics.play(layout);
        double highest = 0, farthest = 0;
        for (int i = 0; i < 300; ++i) {
            physics.letTimePass(kPictureSeconds);
            for (const int id : {kArmId, kOtherArmId}) {
                const Vec3 gone = middleOf(physics.moved().at(id)) - middleOf(placeIn(layout, id));
                highest = std::max(highest, gone.z);
                farthest = std::max(farthest, std::hypot(gone.x, gone.y));
            }
        }
        CHECK_MSG(highest < 0.1 && farthest < 0.4,
                  number(off) + ": up " + number(highest) + ", away " + number(farthest));
    }
}

bool isCalm(const MostMotion& motion) { return motion.wentMetres < 0.02 && motion.degreesPerSecond < 60; }

void checkGoingThroughAndTouchingAgain(bool isArmAnchored, bool isOtherAnchored) {
    const std::vector<double> reaching = startScene().joints(kReachingAhead),
                              aside = startScene().joints(kReachingAside);
    const std::vector<double> otherSide = startScene().joints(kReachingToOtherSide);
    SceneLayout layout = startScene().layout;
    layout.parts[0].isAnchored = isArmAnchored;
    layout.parts.push_back(anotherArm(startScene().joints(kRaisedInBalance), 0.18, -0.04, layout.parts[0].upMetres));
    layout.parts.back().isAnchored = isOtherAnchored;
    const std::string which =
        std::string(isArmAnchored ? "anchored" : "loose") + " into " + (isOtherAnchored ? "anchored" : "loose");
    ScenePhysics physics;
    physics.leadArm({reaching, false});
    physics.play(layout);
    const MostMotion motion = mostMotionDuring(physics, layout, 3);
    CHECK_MSG(isCalm(motion), which + ": " + textOf(motion));

    lead(physics, reaching, aside, 2);
    letTimePass(physics, 1);
    const std::vector<double> otherJointsBefore = physics.robotJoints().at(kOtherArmId);
    const auto went = [&](int id) { return physics.moved().count(id) ? movedMetres(physics, layout, id) : 0; };
    const double armBefore = went(kArmId), otherBefore = went(kOtherArmId);
    const int kStagesAcrossOther = 8;
    double otherTurned = 0;
    for (int stage = 0; stage < kStagesAcrossOther; ++stage) {
        const double from = static_cast<double>(stage) / kStagesAcrossOther, to = (stage + 1.0) / kStagesAcrossOther;
        lead(physics, between(aside, otherSide, from), between(aside, otherSide, to), 0.25);
        otherTurned = std::max(otherTurned, degreesApart(physics.robotJoints().at(kOtherArmId), otherJointsBefore));
    }
    const double farthestWent =
        std::max(std::fabs(went(kArmId) - armBefore), std::fabs(went(kOtherArmId) - otherBefore));
    CHECK_MSG(farthestWent > 0.01 || otherTurned > 5, which + ": one of them went " + number(farthestWent) +
                                                          " m, the other's joints turned " + number(otherTurned));
}

void testReachedIntoAnother() {
    test("loose scene: an arm that reached into another SO-101 before physics began goes through it calmly, and touches it again "
         "once it was apart from it");
    for (const bool isArmAnchored : {false, true}) {
        for (const bool isOtherAnchored : {false, true}) {
            checkGoingThroughAndTouchingAgain(isArmAnchored, isOtherAnchored);
        }
    }
}

void testRealArmPushesAnother() {
    test("loose scene: an arm that follows the real one pushes another SO-101 out of its way");
    const std::vector<double> oneSide = startScene().joints({90, 40, 0, 30, 0, 0.2}),
                              otherSide = startScene().joints({-90, 40, 0, 30, 0, 0.2});
    SceneLayout layout = startScene().layout;
    layout.parts.push_back(anotherArm(folded(), 0.26, -0.02, layout.parts[0].upMetres));
    ScenePhysics physics;
    physics.leadArm({oneSide, true});
    physics.play(layout);
    leadAsRealArm(physics, oneSide, otherSide, 2);
    const double pushedMetres = movedMetres(physics, layout, kOtherArmId);
    CHECK_MSG(pushedMetres > 0.1, number(pushedMetres));
}

void testNotCrushed() {
    test("loose scene: one that cannot give way is not crushed. The arm goes through it, and is let go in it calmly");
    const std::vector<double> raised = startScene().joints(kRaisedInBalance), low = startScene().joints(kLowOverTable);
    SceneLayout layout = startScene().layout;
    layout.parts.push_back(anotherArm(raised, 0.24, 0, layout.parts[0].upMetres));
    layout.parts.back().isAnchored = true;
    ScenePhysics physics;
    physics.leadArm({raised, true});
    physics.play(layout);
    const std::vector<Joint>& joints = startScene().arm.robot.joints;
    for (const double share : {0.25, 0.5, 0.75, 1.0}) {
        leadAsRealArm(physics, between(raised, low, share - 0.25), between(raised, low, share), 0.5);
        for (size_t i = 0; i < joints.size(); ++i) {
            const double angle = physics.robotJoints().at(kOtherArmId)[i];
            const double pastEnd = std::max(joints[i].lower - angle, angle - joints[i].upper);
            CHECK_MSG(joints[i].type == JointType::Fixed || pastEnd < 2 * kRadiansPerDegree,
                      joints[i].name + " is past its end by " + number(pastEnd / kRadiansPerDegree));
        }
    }
    physics.leadArm({low, false});
    const double kUntilMotorsHaveItBackSeconds = 1;
    letTimePass(physics, kUntilMotorsHaveItBackSeconds);
    const MostMotion motion = mostMotionDuring(physics, layout, 3);
    CHECK_MSG(isCalm(motion), textOf(motion));
    const double otherIsOff = degreesApart(physics.robotJoints().at(kOtherArmId), raised);
    CHECK_MSG(otherIsOff < 3, number(otherIsOff));
}

}

void testLooseScenes() {
    testStanding();
    testFoldedStaysWhereItIs();
    testPastTheEnds();
    testOthers();
    testHeldByTheRealArm();
    testTippingOver();
    testAnyPose();
    testInsideEachOther();
    testReachedIntoAnother();
    testRealArmPushesAnother();
    testNotCrushed();
}
