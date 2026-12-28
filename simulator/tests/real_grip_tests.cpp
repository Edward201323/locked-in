// An arm on screen that follows a real one. The real gripper closes on air, where a thing is only on screen.

#include "real_grip_tests.h"

#include <random>

#include "app/led_arm.h"
#include "arm_opens.h"
#include "physics/hollow.h"

namespace {

using physics::Pose;

constexpr int kStepsPerPicture = 4;  // The program hands on where the real arm is once a picture.

int jointOf(int streamedJoint) { return armFiles().arm.jointMaps[streamedJoint].modelJoint; }
double shutOnAir() { return armFiles().arm.robot.joints[jointOf(kGripper)].lower; }  // As far as the real gripper closes.

double smooth(double share) {
    share = std::clamp(share, 0.0, 1.0);
    return share * share * (3 - 2 * share);
}

struct FollowingArm {
    ArmScene& scene;
    LedArm led;
    ArmLead lead;
    long steps = 0;

    FollowingArm(ArmScene& of, const std::vector<double>& measured)
        : scene(of), led(of.arm, armFiles().onFloor, measured), lead{measured, true} {}
    // One step of the world, in which the real arm is measured there.
    void step(const std::vector<double>& measured) {
        if (steps++ % kStepsPerPicture == 0) lead.joints = measured;
        led.beforeStep(scene.world, lead);
        scene.world.step();
    }
    double jawDegrees() const { return scene.world.angle(scene.hinge(kGripper)) / kRadiansPerDegree; }
};

// What the arm did to some bodies.
struct Pressed {
    double deepest = 0, force = 0, fastest = 0;

    void note(const ArmScene& scene, const std::vector<int>& bodies) {
        const auto isIts = [&](int body) { return std::count(bodies.begin(), bodies.end(), body) > 0; };
        for (const Touch& touch : scene.world.touches()) {
            if (!isIts(touch.bodyA) && !isIts(touch.bodyB)) continue;
            if (!scene.isOfArm(touch.bodyA) && !scene.isOfArm(touch.bodyB)) continue;
            deepest = std::max(deepest, -touch.gapMetres), force = std::max(force, touch.forceNewtons);
        }
        for (int body : bodies) fastest = std::max(fastest, length(scene.world.velocity(body)));
    }
};

// Something that lies on the floor, to be taken from both sides.
struct Loose {
    const char* name;
    BodyPlan plan;
    double wide, high;
};
std::vector<Loose> looseThings() {
    const Vec3 small{0.04, 0.04, 0.04}, cup{0.06, 0.06, 0.07};
    return {{"box", bodyOf(physics::box(small), {}, physicsOf(kPlastic)), small.x, small.z},
            {"ball", bodyOf(physics::ball(small), {}, physicsOf(kPlastic)), small.x, small.z},
            {"cup", physics::cup(cup, 0.0025, physicsOf(kPlastic)), cup.x, cup.z}};
}

Pose gripperAt(const std::vector<double>& joints) {
    return armFiles().onFloor * physics::poseOf(forwardKinematics(armFiles().arm.robot, joints)[armFiles().arm.gripperLink]);
}

// The arm with a thing of that width, whose middle is there, between its fingers and so far from the one that does not move. They point
// down and a little outwards, and close from the left and the right.
void take(std::vector<double>& joints, Vec3 middle, double wide, double clear) {
    const double kHalfABar = physics::kBarHandle.barThickness / 2, outwards = std::atan2(middle.y, middle.x - 0.0388);
    for (int round = 0; round < 3; ++round) {  // Each time it is known better where the jaw is.
        const Vec3 towardsJaw = mat3Of(gripperAt(joints).turn).x;
        const Pose bar{middle - towardsJaw * (wide / 2 + clear - kHalfABar), physics::turnAlong({0, 0, outwards - M_PI / 2})};
        ArmOpens::solve(joints, bar, 0, -75 * kRadiansPerDegree);
    }
}
std::vector<double> around(Vec3 middle, double wide, double openDegrees) {
    std::vector<double> joints = modelAngles({0, -10, 40, 50, 90, openDegrees});
    take(joints, middle, wide, 0.003);
    return joints;
}

// The same pose with the place between the fingers elsewhere by so much.
void shift(std::vector<double>& joints, Vec3 by) {
    const Pose gripper = gripperAt(joints);
    const Vec3 pointing = mat3Of(gripper.turn).z * -1;
    ArmOpens::solve(joints, Pose{(gripper * Pose{{-0.003, 0, -0.092}, {}}).position + by, gripper.turn}, 0, std::asin(pointing.z));
}

// What a real arm measures that a hand leads. The fingers are at every moment `off` metres beside the way that it means to go, to a side
// that turns around slowly. All joints tremble, and are told in the steps of their servos.
class Hand {
public:
    Hand(unsigned number, double off) : random_(number), off_(off) {
        side_ = direction();
        around_ = normalize(cross(side_, direction()));
        // An estimate: a hand trembles 6 to 12 times a second, and these make about half a millimetre at the finger tips.
        const double kTremor = 0.05 * kRadiansPerDegree;
        for (Wave& wave : tremor_) wave = {kTremor * between(0.5, 1.5), 2 * M_PI * between(6, 12), 2 * M_PI * between(0, 1)};
    }
    std::vector<double> measured(double seconds, std::vector<double> meant) const {
        const double kSampleSeconds = 1.0 / 120, kSecondsOnceAround = 8, kServoStep = 2 * M_PI / 4096;
        seconds = std::floor(seconds / kSampleSeconds) * kSampleSeconds;
        if (off_ > 0) shift(meant, mat3Of(physics::turnAlong(around_ * (2 * M_PI * seconds / kSecondsOnceAround))) * side_ * off_);
        for (int k = 0; k < kJointCount; ++k) {
            double& angle = meant[jointOf(k)];
            for (const Wave* wave = &tremor_[k * kWaves]; wave != &tremor_[(k + 1) * kWaves]; ++wave) {
                angle += wave->radians * std::sin(wave->perSecond * seconds + wave->phase);
            }
            angle = std::round(angle / kServoStep) * kServoStep;
        }
        double& jaw = meant[jointOf(kGripper)];
        jaw = std::max(jaw, shutOnAir());
        return meant;
    }

private:
    struct Wave {
        double radians, perSecond, phase;
    };
    static constexpr int kWaves = 2;

    double between(double low, double high) { return low + (high - low) * (random_() / 4294967296.0); }
    Vec3 direction() {
        const double up = between(-1, 1), turn = 2 * M_PI * between(0, 1), flat = std::sqrt(1 - up * up);
        return {flat * std::cos(turn), flat * std::sin(turn), up};
    }

    std::mt19937 random_;
    double off_;
    Vec3 side_, around_;
    Wave tremor_[kJointCount * kWaves];
};

void testClosesOnThings() {
    test("real grip: what an arm that follows the real one does to a thing on which that one shuts its gripper all the way");
    for (const Loose& thing : looseThings()) {
        const Vec3 at{0.24, 0, thing.high / 2};
        const std::vector<double> open = around(at, thing.wide, 60), up = around(at + Vec3{0, 0, 0.05}, thing.wide, 60);
        ArmScene scene(open);
        BodyPlan plan = thing.plan;
        plan.pose = {at, {}};
        const int body = scene.world.add(plan);
        FollowingArm arm(scene, open);
        Pressed closing, lifting;
        double shutAt = 0, highest = 0;
        for (long i = 0; i < stepsIn(4); ++i) {
            const double now = i * kStep, shut = smooth((now - 0.5) / 0.4), raised = smooth((now - 1.5) / 1);
            std::vector<double> measured = open;
            for (int k = 0; k < kGripper; ++k) measured[jointOf(k)] += (up[jointOf(k)] - open[jointOf(k)]) * raised;
            measured[jointOf(kGripper)] += (shutOnAir() - measured[jointOf(kGripper)]) * shut;
            arm.step(measured);
            (now < 1.5 ? closing : lifting).note(scene, {body});
            if (now < 1.5) shutAt = arm.jawDegrees();
            highest = scene.world.pose(body).position.z - at.z;
        }
        std::printf("      %-6s: the jaw went to %5.1f degrees of %5.1f, %5.2f mm into it, pressing with up to %9.1f N, and it went at up to "
                    "%5.2f m/s; lifted by 50 mm it was %5.1f mm up, after up to %5.2f m/s\n", thing.name, shutAt,
                    shutOnAir() / kRadiansPerDegree, std::max(closing.deepest, lifting.deepest) * 1000,
                    std::max(closing.force, lifting.force), closing.fastest, highest * 1000, lifting.fastest);
        CHECK_MSG(shutAt > shutOnAir() / kRadiansPerDegree + 10, std::string(thing.name) + ": the jaw went through it, to " + number(shutAt));
        CHECK_MSG(std::max(closing.deepest, lifting.deepest) < 0.001, std::string(thing.name) + ": " + number(closing.deepest) + " m deep");
        CHECK_MSG(std::max(closing.fastest, lifting.fastest) < 0.5, std::string(thing.name) + ": thrown at " + number(closing.fastest));
        CHECK_MSG(highest > 0.04, std::string(thing.name) + ": only " + number(highest) + " m up");
    }

    ArmOpens arm;
    World& world = arm.scene.world;
    FollowingArm following(arm.scene, arm.goals());
    std::vector<Pressed> pressed(arm.things.size());
    std::vector<double> opened(arm.things.size()), shutAt(arm.things.size());
    while (world.seconds() < arm.secondsInAll() + 1) {
        arm.aim(world);
        std::vector<double> measured = arm.goals();
        for (const ArmOpens::Thing& thing : arm.things) {
            const double now = world.seconds() - thing.began;
            if (now >= 0 && world.seconds() < thing.ended - ArmOpens::kLetGo) measured[jointOf(kGripper)] += (shutOnAir() - measured[jointOf(kGripper)]) * smooth(now / 0.4);
        }
        following.step(measured);
        for (size_t i = 0; i < arm.things.size(); ++i) {
            const ArmOpens::Thing& thing = arm.things[i];
            pressed[i].note(arm.scene, {thing.inWorld.frame, thing.inWorld.moving});
            if (world.seconds() < thing.began + 0.8) shutAt[i] = following.jawDegrees();
            if (world.seconds() < thing.ended) opened[i] = world.angle(thing.inWorld.hinge);
        }
    }
    for (size_t i = 0; i < arm.things.size(); ++i) {
        const ArmOpens::Thing& thing = arm.things[i];
        const double unit = thing.plan.hinge.slides ? 1000 : 1 / kRadiansPerDegree;
        std::printf("      %-6s: the jaw went to %5.1f degrees of %5.1f, %5.2f mm into the handle, pressing with up to %9.1f N; it was opened by "
                    "%5.1f %s of %5.1f and went at up to %5.2f m/s, its frame went %5.1f mm\n", thing.name, shutAt[i],
                    shutOnAir() / kRadiansPerDegree, pressed[i].deepest * 1000, pressed[i].force, opened[i] * unit,
                    thing.plan.hinge.slides ? "mm" : "degrees", thing.opens * unit, pressed[i].fastest,
                    length(world.pose(thing.inWorld.frame).position - thing.stands.position) * 1000);
        CHECK_MSG(opened[i] > 0.8 * thing.opens, std::string(thing.name) + ": only opened by " + number(opened[i] * unit));
        CHECK_MSG(pressed[i].deepest < 0.001, std::string(thing.name) + ": " + number(pressed[i].deepest) + " m deep");
        CHECK_MSG(pressed[i].fastest < 0.5, std::string(thing.name) + ": thrown at " + number(pressed[i].fastest));
    }
}

// How a try ended: whether it did what it was to do, and if not, what was wrong with it.
struct Ended {
    std::string wrong;
    double fastest = 0;  // Of the thing, in m/s.
    double deepest = 0;  // It and the arm in each other, in metres.
    double share = 1;    // Of how far it was to be opened.
};

// The hand takes a box of 4 cm from the floor, carries it 20 cm to the side and puts it down.
Ended carriesABox(const Hand& hand) {
    const double kSide = 0.04, kHeld = 60 * kRadiansPerDegree, kClear = 0.006, kHigh = 0.06;
    const Vec3 from{0.21, -0.1, kSide / 2}, to{0.21, 0.1, kSide / 2};
    std::vector<double> meant = around(from + Vec3{0, 0, kHigh}, kSide, 60);
    ArmScene scene(meant);
    BodyPlan plan = bodyOf(physics::box({kSide, kSide, kSide}), {from, physics::turnAlong({0, 0, std::atan2(from.y, from.x - 0.0388)})}, physicsOf(kPlastic));
    const int box = scene.world.add(plan);
    FollowingArm arm(scene, meant);
    const auto turnOf = [&] { return mat3Of(scene.world.pose(box).turn); };
    Pressed pressed;
    double highest = 0;
    // Down, close, up, across, down, open, up again.
    for (double now = 0; now < 9.5; now += kStep) {
        const double shut = smooth((now - 1.5) / 0.6) - smooth((now - 7) / 0.6);
        const double lowered = smooth((now - 0.3) / 1) - smooth((now - 2.3) / 1) + smooth((now - 5.6) / 1.2) - smooth((now - 7.8) / 1);
        const Vec3 middle = from + (to - from) * smooth((now - 3.3) / 2.3) + Vec3{0, 0, kHigh * (1 - lowered)};
        if (arm.steps % kStepsPerPicture == 0) take(meant, middle, kSide, kClear * (1 - shut));
        meant[jointOf(kGripper)] = kHeld + (shutOnAir() - kHeld) * shut;
        arm.step(arm.steps % kStepsPerPicture == 0 ? hand.measured(now, meant) : arm.lead.joints);
        pressed.note(scene, {box});
        highest = std::max(highest, scene.world.pose(box).position.z - kSide / 2);
    }
    const Vec3 at = scene.world.pose(box).position;
    Ended ended{"", pressed.fastest, pressed.deepest};
    if (highest < 0.04) ended.wrong = "was not lifted";
    else if (std::hypot(at.x - to.x, at.y - to.y) > 0.02) ended.wrong = "is " + number(std::hypot(at.x - to.x, at.y - to.y) * 1000) + " mm from where it should be";
    else if (std::fabs(at.z - kSide / 2) > 0.001 || turnOf().z.z < 0.999) ended.wrong = "does not stand on the floor";
    return ended;
}

// Where the real arm is measured while a hand opens the things of arm_opens.h: its fingers go just the way of the handles but for `off`, a
// place in the gripper's axes, and its gripper opens a little wider than they are thick and shuts all the way.
struct HandOpens {
    ArmOpens arm;
    FollowingArm following{arm.scene, arm.goals()};

    explicit HandOpens(physics::Motion motionOfFrames) : arm(physicsOf(kPlastic), physics::Moves::Normal, motionOfFrames) {}
    World& world() { return arm.scene.world; }
    const ArmOpens::Thing* thingAtHand() const {  // The one that is open or being opened.
        const ArmOpens::Thing* found = nullptr;
        for (const ArmOpens::Thing& thing : arm.things) {
            if (arm.scene.world.seconds() >= thing.began) found = &thing;
        }
        return found;
    }
    void step(const std::function<Vec3()>& off, const std::function<std::vector<double>(double, const std::vector<double>&)>& measured) {
        const double kClear = 0.006, now = world().seconds();
        arm.aim(world());
        if (following.steps % kStepsPerPicture != 0) return following.step(following.lead.joints);
        double shut = 0;
        for (const ArmOpens::Thing& thing : arm.things) {
            shut += smooth((now - thing.began) / ArmOpens::kClose) - smooth((now - thing.ended + ArmOpens::kLetGo) / ArmOpens::kLetGo);
        }
        std::vector<double> meant = arm.goals();
        shift(meant, mat3Of(gripperAt(meant).turn) * (Vec3{-kClear * (1 - shut), 0, 0} + off()));
        double& jaw = meant[jointOf(kGripper)];
        jaw += (shutOnAir() - jaw) * shut;
        following.step(measured(now, meant));
    }
};

std::vector<Ended> opensAllThree(const Hand& hand, physics::Motion motionOfFrames) {
    HandOpens run(motionOfFrames);
    const std::vector<ArmOpens::Thing>& things = run.arm.things;
    const World& world = run.world();
    std::vector<Pressed> pressed(things.size());
    std::vector<double> opened(things.size()), left(things.size());
    while (world.seconds() < run.arm.secondsInAll() + 0.5) {
        run.step([] { return Vec3{}; }, [&](double now, const std::vector<double>& meant) { return hand.measured(now, meant); });
        for (size_t i = 0; i < things.size(); ++i) {
            pressed[i].note(run.arm.scene, {things[i].inWorld.frame, things[i].inWorld.moving});
            if (world.seconds() < things[i].ended) opened[i] = world.angle(things[i].inWorld.hinge);
            if (world.seconds() < things[i].ended + ArmOpens::kBack) left[i] = world.angle(things[i].inWorld.hinge);
        }
    }
    std::vector<Ended> all;
    for (size_t i = 0; i < things.size(); ++i) {
        const ArmOpens::Thing& thing = things[i];
        const double unit = thing.plan.hinge.slides ? 1000 : 1 / kRadiansPerDegree;
        const char* const in = thing.plan.hinge.slides ? " mm" : " degrees";
        const Pose frame = world.pose(thing.inWorld.frame);
        const double went = length(frame.position - thing.stands.position);
        Ended ended{"", pressed[i].fastest, pressed[i].deepest, left[i] / thing.opens};
        const double kOpen = 2.0 / 3;  // A cabinet that stands loose turns a little with its door.
        if (opened[i] < kOpen * thing.opens) ended.wrong = "was only opened by " + number(opened[i] * unit) + in;
        else if (left[i] < kOpen * thing.opens) ended.wrong = "was shut again to " + number(left[i] * unit) + in;
        else if (went > 0.03 || mat3Of(frame.turn).z.z < 0.99) ended.wrong = "was pushed " + number(went * 1000) + " mm";
        all.push_back(ended);
    }
    return all;
}

void testHandDoesThings() {
    test("real grip: how often a hand with a tremor, whose way is off by some millimetres, carries a box and opens a drawer, a door and a lid");
    const int kTries = 50;
    const char* const names[]{"box", "drawer", "door", "lid", "drawer, anchored", "door, anchored", "lid, anchored"};
    for (const double off : {0.0, 0.001, 0.003, 0.005}) {
        std::vector<std::vector<Ended>> tries(kTries);
        std::vector<std::thread> threads;
        const int kThreads = 4;
        for (int thread = 0; thread < kThreads; ++thread) {
            threads.emplace_back([&, thread] {
                for (int i = thread; i < kTries; i += kThreads) {
                    const Hand hand(1000 + i, off);
                    tries[i] = {carriesABox(hand)};
                    for (const auto motion : {physics::Motion::Free, physics::Motion::Still}) {
                        for (const Ended& ended : opensAllThree(hand, motion)) tries[i].push_back(ended);
                    }
                }
            });
        }
        for (std::thread& thread : threads) thread.join();
        for (size_t what = 0; what < std::size(names); ++what) {
            int worked = 0;
            double fastest = 0, deepest = 0;
            std::vector<double> shares;
            std::string wrong;
            for (int i = 0; i < kTries; ++i) {
                const Ended& ended = tries[i][what];
                worked += ended.wrong.empty(), shares.push_back(ended.share);
                fastest = std::max(fastest, ended.fastest), deepest = std::max(deepest, ended.deepest);
                if (!ended.wrong.empty() && wrong.size() < 200) wrong += "; " + std::to_string(i) + " " + ended.wrong;
            }
            std::nth_element(shares.begin(), shares.begin() + kTries / 2, shares.end());
            std::printf("      off by %.0f mm, %-16s: %2d of %d worked, half of them opened by %3.0f%% or more, at most %.2f m/s and %.2f mm deep%s\n", off * 1000,
                        names[what], worked, kTries, shares[kTries / 2] * 100, fastest, deepest * 1000, wrong.c_str());
            // An anchored handle cannot give way to the finger that does not either.
            const bool isAnchored = std::string(names[what]).find("anchored") != std::string::npos;
            const double least = isAnchored ? (off < 0.0005 ? 0.96 : off < 0.002 ? 0.8 : 0.4) : off < 0.004 ? 0.96 : 0.7;
            const std::string name = std::string(names[what]) + ", off by " + number(off * 1000) + " mm";
            CHECK_MSG(worked >= least * kTries, name + ": only " + std::to_string(worked) + " worked");
            CHECK_MSG(fastest < 0.5, name + ": thrown at " + number(fastest) + " m/s");
            CHECK_MSG(deepest < 0.003, name + ": " + number(deepest) + " m deep");
        }
        std::fflush(stdout);
    }
}

// Beside the wrist's roll, which is led through the same angles and gives way to nothing.
void testJawFollows() {
    test("real grip: with nothing between its fingers the jaw is where the real one is, as every other joint, however quick it goes");
    std::vector<double> start = modelAngles({0, -60, 60, 40, 0, 0});
    start[jointOf(4)] = start[jointOf(kGripper)];
    ArmScene scene(start);
    FollowingArm arm(scene, start);
    const Hand hand(7, 0);
    double apart = 0, fastest = 0, before = start[jointOf(kGripper)];
    const double kQuick = 6, kStill = 1;
    std::vector<double> measured;
    for (double now = 0; now < kQuick + kStill; now += kStep) {
        // Opened and shut by 100 degrees, first once in 2 seconds and then ever quicker, up to twice a second. Then it stands.
        const double moving = std::min(now, kQuick), degrees = 50 - 50 * std::cos(2 * M_PI * (0.5 * moving + 0.125 * moving * moving));
        measured = start;
        measured[jointOf(kGripper)] = degrees * kRadiansPerDegree;
        measured = hand.measured(moving, measured);
        measured[jointOf(4)] = measured[jointOf(kGripper)];
        arm.step(measured);
        const double jaw = scene.world.angle(scene.hinge(kGripper)), roll = scene.world.angle(scene.hinge(4));
        apart = std::max(apart, std::fabs(jaw - roll) / kRadiansPerDegree);
        fastest = std::max(fastest, std::fabs(jaw - before) / kStep / kRadiansPerDegree), before = jaw;
    }
    const double atRest = std::fabs(arm.jawDegrees() - measured[jointOf(kGripper)] / kRadiansPerDegree);
    std::printf("      at up to %.0f degrees a second it was at most %.6f degrees from there, and at rest %.6f degrees from the measured angle\n", fastest, apart, atRest);
    CHECK_MSG(fastest > 500, number(fastest) + " degrees a second is not quick");
    CHECK_MSG(apart < 0.5, number(apart) + " degrees");
    CHECK_MSG(atRest < 0.5, number(atRest) + " degrees at rest");
}

// Beside the same arm with nothing between its fingers.
void testLetsGo() {
    test("real grip: the jaw lets go as soon as the real one opens, and is with it again at once");
    const Loose box = looseThings()[0];
    const Vec3 at{0.24, 0, box.high / 2};
    const std::vector<double> open = around(at, box.wide, 60);
    ArmScene holding(open), empty(open);
    BodyPlan plan = box.plan;
    plan.pose = {at, {}};
    holding.world.add(plan);
    FollowingArm arm(holding, open), free(empty, open);
    const double kOpens = 1.5;
    double held = 0, shut = 0, letGo = 0, back = 0;
    for (double now = 0; now < 3; now += kStep) {
        std::vector<double> measured = open;
        measured[jointOf(kGripper)] += (shutOnAir() - open[jointOf(kGripper)]) * (smooth((now - 0.3) / 0.6) - smooth((now - kOpens) / 0.15));
        arm.step(measured), free.step(measured);
        if (now < kOpens) held = arm.jawDegrees(), shut = free.jawDegrees();
        if (now > kOpens && letGo == 0 && free.jawDegrees() > held) letGo = now;  // From here on nothing is between the fingers.
        if (std::fabs(arm.jawDegrees() - free.jawDegrees()) > 0.5) back = now;
    }
    std::printf("      it held at %.1f degrees; opened again in 0.15 seconds, it was with the empty one %.0f ms after that had come so far\n", held, (back - letGo) * 1000);
    CHECK_MSG(held > shut + 10, "it held at " + number(held) + " degrees, and the empty one was at " + number(shut));
    CHECK_MSG(back - letGo < 0.15, number(back - letGo) + " s");
}

// A hand that looks at the real arm runs it into whatever is only on screen.
void testRunsIntoThings() {
    test("real grip: whatever the arm runs into, nothing flies off, its jaw stays between its end stops, and is where the real one is once nothing touches it");
    const Joint& hinge = armFiles().arm.robot.joints[jointOf(kGripper)];
    const double lowest = hinge.lower, highest = hinge.upper + 12.5 * kRadiansPerDegree;  // As addArm sets them.
    double beyond = 0, apart = 0, fastest = 0;
    int touched = 0, free = 0;
    for (int run = 0; run < 24; ++run) {
        std::mt19937 random(run);
        const auto between = [&](double low, double high) { return low + (high - low) * (random() / 4294967296.0); };
        const auto anyPose = [&] {
            return modelAngles({between(-60, 60), between(-30, 60), between(-40, 60), between(-60, 90), between(-90, 90), between(0, 90)});
        };
        std::vector<double> from = modelAngles({0, -100, 90, 60, 0, 10}), to = anyPose();
        ArmScene scene(from);
        World& world = scene.world;
        // Nothing is inside anything else at first, or that would throw it.
        std::vector<int> things;
        for (int i = 0; i < 12; ++i) {
            const double side = between(0.03, 0.06), x = between(0.15, 0.35), y = between(-0.25, 0.25);
            things.push_back(world.add(bodyOf(i % 3 ? physics::box({side, side, side}) : physics::ball({side, side, side}), {{x, y, 0.3 + 0.07 * i}, {}}, physicsOf(kPlastic))));
        }
        BodyPlan wall = bodyOf(physics::box({0.02, 0.1, 0.25}), {{0.3, between(0.12, 0.2), 0.125}, {}}, physicsOf(kPlastic));
        wall.motion = physics::Motion::Still;
        world.add(wall);
        const Vec3 cabinet{0.12, 0.12, 0.10};
        for (const auto motion : {physics::Motion::Still, physics::Motion::Free}) {
            const Vec3 at = motion == physics::Motion::Still ? Vec3{0.28, between(-0.25, -0.15), 0} : Vec3{0.45, between(-0.05, 0.05), 0};
            addOpenable(world, openable(formOf(physics::OpenableKind::CabinetWithDoor, cabinet, 0.004), physicsOf(kPlastic), physics::Moves::Normal),
                        {{at.x, at.y, cabinet.z / 2}, physics::turnAlong({0, 0, between(-3, 3)})}, motion);
        }
        FollowingArm arm(scene, from);
        // Every 0.7 seconds it is somewhere else.
        const double kGoes = 0.7;
        for (long i = 0; i < stepsIn(8); ++i) {
            const double now = i * kStep, share = smooth(std::fmod(now, kGoes) / kGoes);
            if (i > 0 && std::fmod(now, kGoes) < kStep) from = to, to = anyPose();
            std::vector<double> measured = from;
            for (size_t k = 0; k < measured.size(); ++k) measured[k] += (to[k] - from[k]) * share;
            arm.step(measured);
            const double jaw = world.angle(scene.hinge(kGripper));
            touched += world.isTouched(scene.hinge(kGripper));
            beyond = std::max({beyond, lowest - jaw, jaw - highest, std::isfinite(jaw) ? 0 : 1e300});
            for (const int thing : things) fastest = std::max(fastest, length(world.velocity(thing)));
        }
        std::vector<double> away = modelAngles({0, -100, 90, 60, 0, 10});
        for (long i = 0; i < stepsIn(1); ++i) arm.step(away);
        if (world.isTouched(scene.hinge(kGripper))) continue;
        ++free, apart = std::max(apart, std::fabs(arm.jawDegrees() - away[jointOf(kGripper)] / kRadiansPerDegree));
    }
    std::printf("      in 24 runs its jaw was touched in %d steps and went at most %.3f degrees past an end stop; in %d nothing touched it in the end, and it "
                "was at most %.4f degrees from the real one. The fastest thing went %.1f m/s\n", touched, beyond / kRadiansPerDegree, free, apart, fastest);
    CHECK_MSG(touched > 1000, "only touched in " + std::to_string(touched) + " steps");
    CHECK_MSG(beyond < 1 * kRadiansPerDegree, number(beyond / kRadiansPerDegree) + " degrees past an end stop");
    CHECK_MSG(fastest < 20, "a thing flew off at " + number(fastest) + " m/s");
    CHECK_MSG(free > 12, "it was free in the end in only " + std::to_string(free) + " runs");
    CHECK_MSG(apart < 0.5, number(apart) + " degrees from the real one in the end");
}

// What the jaw does to a thing: how hard it presses once it is shut, and how high that is when the arm has gone up by 50 mm.
struct Held {
    double newtons = 0, millimetresUp = 0, jawDegrees = 0, deepest = 0, fastest = 0;
};
// By the sliders the jaw has its motor from the start. The other joints are held just where they are led then too, or the arm would sag
// and take the thing somewhere else between its fingers. `beside` is how far the thing stands from where the gripper goes for it.
Held holds(const Loose& thing, double grams, double shutDegrees, bool isMeasured, Vec3 beside = {}) {
    const Vec3 at{0.24, 0, thing.high / 2};
    const std::vector<double> open = around(at, thing.wide, 60), up = around(at + Vec3{0, 0, 0.05}, thing.wide, 60);
    ArmScene scene(open);
    BodyPlan plan = thing.plan;
    plan.pose = {at + beside, {}};
    if (grams > 0) {
        const physics::Mass own = physics::massOf(plan.pieces);
        const double heavier = grams / 1000 / own.kg;
        plan.mass = physics::Mass{own.kg * heavier, own.centre, {own.inertia.x * heavier, own.inertia.y * heavier, own.inertia.z * heavier}};
    }
    const int body = scene.world.add(plan), jaw = scene.body("moving_jaw_so101_v1_link");
    FollowingArm arm(scene, open);
    arm.lead.isMeasured = isMeasured;
    for (int k = 0; k < kGripper && !isMeasured; ++k) scene.world.setOnPath(scene.hinge(k), true);
    Pressed pressed;
    Held held;
    for (double now = 0; now < 5; now += kStep) {
        std::vector<double> measured = open;
        for (int k = 0; k < kGripper; ++k) measured[jointOf(k)] += (up[jointOf(k)] - open[jointOf(k)]) * smooth((now - 1.5) / 1.5);
        measured[jointOf(kGripper)] += (shutDegrees * kRadiansPerDegree - measured[jointOf(kGripper)]) * smooth((now - 0.3) / 0.6);
        arm.step(measured);
        pressed.note(scene, {body});
        if (now < 1.5) {
            held.newtons = 0, held.jawDegrees = arm.jawDegrees();
            for (const Touch& touch : scene.world.touches()) {
                const bool isIts = (touch.bodyA == body && touch.bodyB == jaw) || (touch.bodyA == jaw && touch.bodyB == body);
                if (isIts) held.newtons += touch.forceNewtons;
            }
        }
    }
    held.millimetresUp = (scene.world.pose(body).position.z - at.z) * 1000;
    held.deepest = pressed.deepest, held.fastest = pressed.fastest;
    return held;
}

// The heaviest that it lifts, in grams, if every lighter one is held too.
double heaviestHeld(const Loose& thing, bool isMeasured, Vec3 beside) {
    double low = 1, high = 3000;
    while (high / low > 1.03) {
        const double grams = std::sqrt(low * high);
        (holds(thing, grams, shutOnAir() / kRadiansPerDegree, isMeasured, beside).millimetresUp > 40 ? low : high) = grams;
    }
    return low;
}

void testHoldsAsFirmly() {
    test("real grip: a jaw that follows the real one holds things as firmly as one that the sliders shut just as far");
    for (const Loose& thing : looseThings()) {
        const std::string name = thing.name;
        const double contact = holds(thing, 0, shutOnAir() / kRadiansPerDegree, false).jawDegrees;
        for (const double beyond : {3.0, 6.0, 1000.0}) {
            const double shut = std::max(contact - beyond, shutOnAir() / kRadiansPerDegree);
            const Held bySliders = holds(thing, 0, shut, false), byHand = holds(thing, 0, shut, true);
            std::printf("      %-4s, shut to %5.1f degrees: by the sliders %5.2f N at %5.2f degrees, at most %.3f mm deep and %.2f m/s, and %4.1f mm up; "
                        "by hand %5.2f N at %5.2f degrees, %.3f mm, %.2f m/s and %4.1f mm\n", thing.name, shut, bySliders.newtons, bySliders.jawDegrees,
                        bySliders.deepest * 1000, bySliders.fastest, bySliders.millimetresUp, byHand.newtons, byHand.jawDegrees, byHand.deepest * 1000,
                        byHand.fastest, byHand.millimetresUp);
            CHECK_MSG(std::fabs(byHand.newtons / bySliders.newtons - 1) < 0.1, name + ": " + number(byHand.newtons) + " N by hand, " + number(bySliders.newtons));
            CHECK_MSG(byHand.deepest < 1.1 * bySliders.deepest + 5e-5, name + ": " + number(byHand.deepest) + " m deep by hand, " + number(bySliders.deepest));
            CHECK_MSG(byHand.fastest < 1.1 * bySliders.fastest + 0.02, name + ": " + number(byHand.fastest) + " m/s by hand, " + number(bySliders.fastest));
        }
        // Not every lighter one is held. A cup slips now and then from two thirds of the heaviest on, and one that does ends the search
        // too soon. So it is done from seven places, and the means count.
        const int kPlaces = 7;
        double mean[2]{};
        for (const bool isMeasured : {false, true}) {
            std::printf("      %-4s, shut all the way %s: it lifts up to", thing.name, isMeasured ? "by hand       " : "by the sliders");
            for (int place = 0; place < kPlaces; ++place) {
                const double grams = heaviestHeld(thing, isMeasured, {(place - kPlaces / 2) * 0.0001, 0, 0});
                mean[isMeasured] += grams / kPlaces;
                std::printf(" %.0f", grams);
            }
            std::printf(" g, on average %.0f g\n", mean[isMeasured]);
        }
        CHECK_MSG(mean[1] > 0.9 * mean[0], name + ": only " + number(mean[1]) + " g by hand, " + number(mean[0]) + " by the sliders");
    }
}

// How far the way of a hand may be from that of a handle, which goes in an arc or a line of its own.
void testHowFarOff() {
    test("real grip: how far a hand may be from the way of a handle before that slips out of the fingers");
    const std::pair<const char*, Vec3> sides[]{{"towards the jaw", {1, 0, 0}},  {"away from the jaw", {-1, 0, 0}}, {"past the handle", {0, 0, -1}},
                                               {"back from the handle", {0, 0, 1}}, {"along its bar", {0, 1, 0}},    {"along it the other way", {0, -1, 0}}};
    const double kMost = 30;  // Millimetres.
    struct Slack {
        double millimetres[3]{};
    };
    Slack found[2][std::size(sides)];
    std::vector<std::thread> threads;
    for (const int isAnchored : {0, 1}) {
        for (size_t side = 0; side < std::size(sides); ++side) {
            threads.emplace_back([&, isAnchored, side] {
                bool isLost[3]{};
                for (double off = 1; off <= kMost && !(isLost[0] && isLost[1] && isLost[2]); off += off < 10 ? 1 : 2) {
                    HandOpens run(isAnchored ? physics::Motion::Still : physics::Motion::Free);
                    bool isHeld[3]{};
                    while (run.world().seconds() < run.arm.things.back().ended) {
                        const ArmOpens::Thing* const thing = run.thingAtHand();
                        const double pulled = thing ? smooth((run.world().seconds() - thing->began - ArmOpens::kClose) / ArmOpens::kPull) : 0;
                        run.step([&] { return sides[side].second * (off / 1000 * pulled); }, [](double, const std::vector<double>& meant) { return meant; });
                        for (size_t i = 0; i < run.arm.things.size(); ++i) {
                            const ArmOpens::Thing& own = run.arm.things[i];
                            if (std::fabs(run.world().seconds() - (own.ended - ArmOpens::kLetGo)) > kStep) continue;
                            for (const Touch& touch : run.world().touches()) {
                                isHeld[i] |= (touch.bodyA == own.inWorld.moving || touch.bodyB == own.inWorld.moving) &&
                                             (run.arm.scene.isOfArm(touch.bodyA) || run.arm.scene.isOfArm(touch.bodyB)) &&
                                             run.world().angle(own.inWorld.hinge) > 0.5 * own.opens;
                            }
                        }
                    }
                    for (int i = 0; i < 3; ++i) {
                        if (!isHeld[i]) isLost[i] = true;
                        if (!isLost[i]) found[isAnchored][side].millimetres[i] = off;
                    }
                }
            });
        }
    }
    for (std::thread& thread : threads) thread.join();
    for (const int isAnchored : {0, 1}) {
        for (size_t side = 0; side < std::size(sides); ++side) {
            const Slack& slack = found[isAnchored][side];
            std::printf("      %s, %-22s: the drawer is held up to %2.0f mm off, the door up to %2.0f, the lid up to %2.0f, of %.0f tried\n",
                        isAnchored ? "anchored" : "loose   ", sides[side].first, slack.millimetres[0], slack.millimetres[1], slack.millimetres[2], kMost);
            const double least = *std::min_element(std::begin(slack.millimetres), std::end(slack.millimetres));
            CHECK_MSG(least >= (isAnchored ? 2 : 5), std::string(sides[side].first) + ": slips at " + number(least + 1) + " mm");
        }
    }
}

}

void testRealGrip() {
    testClosesOnThings();
    testJawFollows();
    testLetsGo();
    testRunsIntoThings();
    testHoldsAsFirmly();
}

void testPretendHand() { testHandDoesThings(); }

void testHandOff() { testHowFarOff(); }
