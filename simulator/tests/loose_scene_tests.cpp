#include "loose_scene_tests.h"

#include <cstring>

#include "app/scene_physics.h"
#include "scene_with_arm.h"

namespace {
const double kPictureSeconds = 1.0 / 60;
const int kArmId = 1, kOtherArmId = 3;  // By their parts' ids. The table is 2.
const Pose kRaisedInBalance{0, -30, -75, -5, 0, 0.3};
const Pose kReachingAhead{0, -10, -75, -5, 0, 0.3};
const Pose kReachingAside{90, -10, -75, -5, 0, 0.3};
const Pose kReachingToOtherSide{-90, -10, -75, -5, 0, 0.3};
const Pose kLowOverTable{0, 20, 10, 60, 0, 0.3};
const Pose kStretchedTooFar{0, 75, -60, 0, 0, 0.3};

const SceneWithArm& startScene() {
    static SceneWithArm scene(false);
    static const bool isOnSlab = (scene.layout = onSmallSlab(scene.layout), true);
    static_cast<void>(isOnSlab);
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
    double up = 0;
    for (int axis = 0; axis < 3; ++axis) up += now.at(2, axis) * placed.at(2, axis);
    return std::acos(std::clamp(up, -1.0, 1.0)) / kRadiansPerDegree;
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
    for (long picture = std::lround(seconds / kPictureSeconds); picture > 0; --picture) physics.letTimePass(kPictureSeconds);
}

void lead(ScenePhysics& physics, const std::vector<double>& from, const std::vector<double>& to, double seconds) {
    const long pictures = std::lround(seconds / kPictureSeconds);
    for (long i = 1; i <= pictures; ++i) {
        const double share = (1 - std::cos(M_PI * i / pictures)) / 2;
        std::vector<double> joints = from;
        for (size_t k = 0; k < joints.size(); ++k) joints[k] += (to[k] - from[k]) * share;
        physics.leadArm({joints, false});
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
        if (!isAnchored) CHECK_MSG(movedMetres(physics, layout, kArmId) < 0.002, number(movedMetres(physics, layout, kArmId)));
    }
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
    // The other one stands folded just to the left of where the arm sweeps.
    const auto sweep = [&](bool isAnchored) {
        SceneLayout layout = startScene().layout;
        layout.parts[0].isAnchored = true;
        layout.parts.push_back(anotherArm(folded(), 0.17, 0.2, layout.parts[0].upMetres));
        layout.parts.back().isAnchored = isAnchored;
        Pose from = kLowOverTable, to = kLowOverTable;
        from[0] = 40;
        to[0] = -80;
        ScenePhysics physics;
        physics.leadArm({startScene().joints(from), false});
        physics.play(layout);
        lead(physics, startScene().joints(from), startScene().joints(to), 3);
        return physics.moved().count(kOtherArmId) ? movedMetres(physics, layout, kOtherArmId) : 0;
    };
    CHECK_MSG(sweep(false) > 0.02, number(sweep(false)));
    CHECK(sweep(true) == 0);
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
    CHECK(beside.moved().size() == 1 && middleOf(placeIn(two, kOtherArmId)).z - middleOf(beside.moved().at(kOtherArmId)).z > 0.045);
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
    CHECK_MSG(onItsFeet.tippedOver().empty() && leaningDegrees(onItsFeet, askew, kArmId) > 14, number(leaningDegrees(onItsFeet, askew, kArmId)));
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
            if (physics.moved().count(id)) most.wentMetres = std::max(most.wentMetres, movedMetres(physics, layout, id));
        }
        const std::vector<double> arm = *physics.armJoints(), other = physics.robotJoints().at(kOtherArmId);
        const double turned = std::max(degreesApart(arm, armBefore), degreesApart(other, otherBefore));
        most.degreesPerSecond = std::max(most.degreesPerSecond, turned / kPictureSeconds);
        armBefore = arm;
        otherBefore = other;
    }
    return most;
}

std::vector<double> between(const std::vector<double>& from, const std::vector<double>& to, double share) {
    std::vector<double> joints = from;
    for (size_t i = 0; i < joints.size(); ++i) joints[i] += (to[i] - from[i]) * share;
    return joints;
}

void leadAsRealArm(ScenePhysics& physics, const std::vector<double>& from, const std::vector<double>& to, double seconds) {
    const long pictures = std::lround(seconds / kPictureSeconds);
    for (long i = 1; i <= pictures; ++i) {
        physics.leadArm({between(from, to, static_cast<double>(i) / pictures), true});
        physics.letTimePass(kPictureSeconds);
    }
}

void testAnyPose() {
    test("loose scene: an arm that begins in any pose, also deep in the floor or in itself, is not thrown and keeps its numbers, anchored or loose");
    struct Starts {
        int seed, first, count;
    };
    const Starts kStarts[] = {{4100, 0, 100}, {4100, 348, 1}, {4300, 21, 1}, {2, 317, 1}, {2, 386, 1}, {1, 222, 1}};
    const double kSeconds = 1.5, kThrownRadiansPerSecond = 20, kReachMetres = 0.45, kFastestFallMetresPerSecond = std::sqrt(2 * 9.81 * kReachMetres);
    const std::vector<Joint>& ofModel = startScene().arm.robot.joints;
    const auto turning = std::count_if(ofModel.begin(), ofModel.end(), [](const Joint& joint) { return joint.type == JointType::Revolute; });
    for (const bool isAnchored : {true, false}) {
        SceneLayout layout = startScene().layout;
        layout.parts.resize(1);
        layout.parts[0].isAnchored = isAnchored;
        layout.parts[0].upMetres = 0;
        int deepInFloor = 0;
        for (const Starts& starts : kStarts) {
            Random random(starts.seed);
            for (int arm = 0; arm < starts.first + starts.count; ++arm) {
                std::vector<double> joints(ofModel.size());
                for (size_t i = 0; i < joints.size(); ++i) {
                    if (ofModel[i].type == JointType::Revolute) joints[i] = random.between(0.9 * ofModel[i].lower, 0.9 * ofModel[i].upper);
                }
                if (arm < starts.first) continue;
                SceneBodies bodies = bodiesOf(layout, joints);
                physics::World& world = bodies.world;
                const int base = bodies.robots.at(kArmId).arm.inWorld().base;
                CHECK(world.hingeCount() == turning);
                double lowest = 1;
                for (int i = 1; i < world.pieceCount(); ++i) lowest = std::min(lowest, world.placed(i).farthest({0, 0, -1}).z - layout.floorZ);
                deepInFloor += lowest < -0.03;
                double fastest = 0, baseFastest = 0;
                for (long step = std::lround(kSeconds / physics::World::kStepSeconds); step > 0; --step) {
                    world.step();
                    baseFastest = std::max(baseFastest, FINITE(length(world.velocity(base))));
                    for (int hinge = 0; hinge < world.hingeCount(); ++hinge) {
                        FINITE(world.angle(hinge));
                        fastest = std::max(fastest, FINITE(std::fabs(world.turningSpeed(hinge))));
                    }
                }
                const std::string which = std::string(isAnchored ? "anchored" : "loose") + ", seed " + std::to_string(starts.seed) + ", arm " + std::to_string(arm);
                CHECK_MSG(fastest < kThrownRadiansPerSecond, which + ": a joint turned at " + number(fastest) + " radians/s");
                CHECK_MSG(baseFastest < kFastestFallMetresPerSecond, which + ": its base went at " + number(baseFastest) + " m/s, faster than it can fall");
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
        CHECK_MSG(highest < 0.1 && farthest < 0.4, number(off) + ": up " + number(highest) + ", away " + number(farthest));
    }

    test("loose scene: an arm that reached into another SO-101 before physics began goes through it calmly, and touches it again "
         "once it was apart from it");
    const std::vector<double> reaching = startScene().joints(kReachingAhead), aside = startScene().joints(kReachingAside), beyond = startScene().joints(kReachingToOtherSide);
    const std::vector<double> standing = startScene().joints(kRaisedInBalance);
    const auto putInReach = [&](SceneLayout& layout) { layout.parts.push_back(anotherArm(standing, 0.18, -0.04, layout.parts[0].upMetres)); };
    for (const bool isArmAnchored : {false, true}) {
        for (const bool isOtherAnchored : {false, true}) {
            SceneLayout layout = startScene().layout;
            layout.parts[0].isAnchored = isArmAnchored;
            putInReach(layout);
            layout.parts.back().isAnchored = isOtherAnchored;
            const std::string which = std::string(isArmAnchored ? "anchored" : "loose") + " into " + (isOtherAnchored ? "anchored" : "loose");
            ScenePhysics physics;
            physics.leadArm({reaching, false});
            physics.play(layout);
            const MostMotion motion = mostMotionDuring(physics, layout, 3);
            CHECK_MSG(motion.wentMetres < 0.02 && motion.degreesPerSecond < 60, which + ": " + textOf(motion));
            lead(physics, reaching, aside, 2);
            letTimePass(physics, 1);
            const std::vector<double> before = physics.robotJoints().at(kOtherArmId);
            const auto went = [&](int id) { return physics.moved().count(id) ? movedMetres(physics, layout, id) : 0; };
            const double armBefore = went(kArmId), otherBefore = went(kOtherArmId);
            double turned = 0;
            for (int part = 0; part < 8; ++part) {  // Across the other one, which is in its way.
                lead(physics, between(aside, beyond, part / 8.0), between(aside, beyond, (part + 1) / 8.0), 0.25);
                turned = std::max(turned, degreesApart(physics.robotJoints().at(kOtherArmId), before));
            }
            const double most = std::max(std::fabs(went(kArmId) - armBefore), std::fabs(went(kOtherArmId) - otherBefore));
            CHECK_MSG(most > 0.01 || turned > 5, which + ": one of them went " + number(most) + " m, the other's joints turned " + number(turned));
        }
    }

    test("loose scene: an arm that follows the real one pushes another SO-101 out of its way");
    const std::vector<double> left = startScene().joints({90, 40, 0, 30, 0, 0.2}), right = startScene().joints({-90, 40, 0, 30, 0, 0.2});
    SceneLayout inTheWay = startScene().layout;
    inTheWay.parts.push_back(anotherArm(folded(), 0.26, -0.02, inTheWay.parts[0].upMetres));
    ScenePhysics pushing;
    pushing.leadArm({left, true});
    pushing.play(inTheWay);
    leadAsRealArm(pushing, left, right, 2);
    const double pushedMetres = movedMetres(pushing, inTheWay, kOtherArmId);
    CHECK_MSG(pushedMetres > 0.1, number(pushedMetres));

    test("loose scene: one that cannot give way is not crushed. The arm goes through it, and is let go in it calmly");
    SceneLayout layout = startScene().layout;
    layout.parts.push_back(anotherArm(standing, 0.24, 0, layout.parts[0].upMetres));
    layout.parts.back().isAnchored = true;
    const std::vector<double> ahead = startScene().joints(kLowOverTable);
    ScenePhysics physics;
    physics.leadArm({standing, true});
    physics.play(layout);
    const std::vector<Joint>& joints = startScene().arm.robot.joints;
    for (const double share : {0.25, 0.5, 0.75, 1.0}) {
        leadAsRealArm(physics, between(standing, ahead, share - 0.25), between(standing, ahead, share), 0.5);
        for (size_t i = 0; i < joints.size(); ++i) {
            const double angle = physics.robotJoints().at(kOtherArmId)[i], past = std::max(joints[i].lower - angle, angle - joints[i].upper);
            CHECK_MSG(joints[i].type == JointType::Fixed || past < 2 * kRadiansPerDegree, joints[i].name + " is past its end by " + number(past / kRadiansPerDegree));
        }
    }
    physics.leadArm({ahead, false});
    letTimePass(physics, 1);  // Until its motors have it back where it was.
    const MostMotion motion = mostMotionDuring(physics, layout, 3);
    CHECK_MSG(motion.wentMetres < 0.02 && motion.degreesPerSecond < 60, textOf(motion));
    CHECK_MSG(degreesApart(physics.robotJoints().at(kOtherArmId), standing) < 3, number(degreesApart(physics.robotJoints().at(kOtherArmId), standing)));
}

}

void testLooseScenes() {
    testStanding();
    testOthers();
    testHeldByTheRealArm();
    testTippingOver();
    testAnyPose();
    testInsideEachOther();
}
