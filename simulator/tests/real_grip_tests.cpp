// An arm on screen that follows a real one. The real gripper closes on air, where a thing is only on screen. For now the one on screen
// shuts right through it.

#include "real_grip_tests.h"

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
        CHECK_MSG(shutAt < shutOnAir() / kRadiansPerDegree + 0.1 && closing.deepest > 0.01, std::string(thing.name) + " was not shut through");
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
        CHECK_MSG(shutAt[i] < shutOnAir() / kRadiansPerDegree + 0.1 && opened[i] < 0.7 * thing.opens, std::string(thing.name) + " was not shut through");
    }
}

}

void testRealGrip() { testClosesOnThings(); }
