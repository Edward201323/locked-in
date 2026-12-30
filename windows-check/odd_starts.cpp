#include <atomic>
#include <cstring>
#include <mutex>

#include "../simulator/tests/arm_scene.h"
#include "physics/hollow.h"
#include "physics/openable.h"

namespace {
using physics::ball;
using physics::bodyOf;
using physics::box;
using physics::cylinder;
using physics::HingePlan;
using physics::Mat3;
using physics::Openable;
using physics::OpenableForm;
using physics::Placed;
using physics::Pose;
using physics::Quat;
using physics::Settings;
using physics::ShapePtr;
using physics::turnAlong;

const double kThrown = 0.5;

struct Outcome {
    double count = 0;
    double value = 0;
    double other = 0;
    double inside = 0;
};

template <typename Run>
std::vector<Outcome> runAll(int from, int count, Run run) {
    std::vector<Outcome> all(count);
    std::atomic<int> next{0};
    std::vector<std::thread> threads;
    const int most = std::max(1u, std::thread::hardware_concurrency() - 2);
    for (int i = 0; i < std::min(most, count); ++i) {
        threads.emplace_back([&] {
            for (int k = next++; k < count; k = next++) all[k] = run(from + k);
        });
    }
    for (std::thread& thread : threads) thread.join();
    return all;
}

void say(const std::string& name, const std::vector<Outcome>& all, int from, double scale) {
    double sum = 0, most = 0, mostOther = 0, stillInside = 0, both = 0;
    std::string seeds;
    int named = 0, thingsThrown = 0;
    std::vector<double> values;
    for (size_t i = 0; i < all.size(); ++i) {
        sum += all[i].count;
        most = std::max(most, all[i].value);
        mostOther = std::max(mostOther, all[i].other);
        stillInside += all[i].inside;
        thingsThrown += all[i].other > kThrown;
        both += all[i].inside > 0 && all[i].count > 0;
        values.push_back(all[i].value);
        if (all[i].count > 0 && named++ < 8) seeds += " " + std::to_string(from + i);
    }
    std::sort(values.begin(), values.end());
    std::printf(
        "%-34s %6g of %6g   99 of 100 %8.4f  most %8.4f  other %8.4f faster than 0.5: %-4d  inside %-4g of them counted %-3g "
        "seeds%s\n",
        name.c_str(), sum, all.size() * scale, values[values.size() * 99 / 100], most, mostOther, thingsThrown, stillInside, both,
        seeds.c_str());
    std::fflush(stdout);
}

Quat randomTurn(Random& random) { return turnAlong(random.direction() * random.between(0, M_PI)); }

physics::Material bouncing(double restitution) {
    physics::Material material;
    material.restitution = restitution;
    return material;
}

ShapePtr thinShape(const std::string& name) {
    if (name == "stick") return box({0.002, 0.002, 0.014});
    if (name == "rod") return cylinder({0.003, 0.003, 0.014});
    if (name == "plate") return box({0.012, 0.01, 0.002});
    if (name == "disc") return cylinder({0.012, 0.012, 0.002});
    if (name == "cube") return box({0.01, 0.01, 0.01});
    if (name == "drum") return cylinder({0.01, 0.01, 0.01});
    if (name == "ball") return ball({0.01, 0.01, 0.01});
    if (name == "needle") return cylinder({0.002, 0.002, 0.03});
    if (name == "strip") return box({0.002, 0.006, 0.02});
    return ball({0.004, 0.004, 0.004});
}

Outcome closedBox(const ShapePtr& shape, double speed, int seed) {
    Random random(1000 + seed);
    World world(Settings{{0, 0, 0}, false});
    for (int axis = 0; axis < 3; ++axis) {
        for (int sign : {-1, 1}) {
            const double at = sign * 0.035;
            const Vec3 size = axis == 0 ? Vec3{0.01, 0.1, 0.1} : axis == 1 ? Vec3{0.1, 0.01, 0.1} : Vec3{0.1, 0.1, 0.01};
            world.add(bodyOf(box(size), {axis == 0 ? Vec3{at, 0, 0} : axis == 1 ? Vec3{0, at, 0} : Vec3{0, 0, at}, {}},
                             physicsOf(kTableTop), Motion::Still));
        }
    }
    std::vector<int> bodies;
    for (int k = 0; k < 4; ++k) {
        const Vec3 place{0.02 * (k % 2) - 0.01, 0.02 * (k / 2) - 0.01, random.between(-0.01, 0.01)};
        const Quat turn = randomTurn(random);
        BodyPlan plan = bodyOf(shape, {place, turn}, bouncing(1));
        plan.velocity = random.direction() * speed;
        plan.spin = random.direction() * (seed % 2 ? 500 : 20);
        bodies.push_back(world.add(plan));
    }
    for (long i = stepsIn(0.5); i > 0; --i) world.step();
    Outcome outcome;
    for (int body : bodies) {
        const Vec3 at = world.pose(body).position;
        const double far = std::max({std::fabs(at.x), std::fabs(at.y), std::fabs(at.z)});
        outcome.count += !(far <= 0.031);
        outcome.value = std::max(outcome.value, length(world.velocity(body)));
    }
    return outcome;
}

std::vector<double> randomJoints(Random& random) {
    const Robot& robot = armFiles().arm.robot;
    std::vector<double> joints(robot.joints.size());
    for (size_t i = 0; i < joints.size(); ++i) {
        if (robot.joints[i].type != JointType::Revolute) continue;
        joints[i] = random.between(0.9 * robot.joints[i].lower, 0.9 * robot.joints[i].upper);
    }
    return joints;
}

double lowestOfLinks(const std::vector<double>& joints) {
    const Robot& robot = armFiles().arm.robot;
    const std::vector<Mat4> poses = forwardKinematics(robot, joints);
    double lowest = 1;
    for (size_t link = 0; link < robot.links.size(); ++link) {
        if (static_cast<int>(link) == robot.root) continue;
        const Pose at = armFiles().onFloor * physics::poseOf(poses[link]);
        for (const physics::Piece& piece : armFiles().pieces.ofLink[link]) {
            const Pose there = at * piece.pose;
            const Placed placed{piece.shape.get(), there.position, mat3Of(there.turn)};
            lowest = std::min(lowest, placed.farthest({0, 0, -1}).z);
        }
    }
    return lowest;
}

double gapBetween(const World& world, const std::vector<int>& some, const std::vector<int>& others) {
    double least = 1;
    const auto isIn = [](const std::vector<int>& all, int body) { return std::find(all.begin(), all.end(), body) != all.end(); };
    for (int i = 0; i < world.pieceCount(); ++i) {
        if (!isIn(some, world.bodyOfPiece(i))) continue;
        for (int k = 0; k < world.pieceCount(); ++k) {
            if (isIn(others, world.bodyOfPiece(k))) least = std::min(least, nearest(world.placed(i), world.placed(k), {}).gap);
        }
    }
    return least;
}

struct Watched {
    int body;
    std::vector<Vec3> corners;
    double highest;
};

std::vector<Watched> watch(const World& world, const std::vector<int>& bodies) {
    std::vector<Watched> all;
    for (int body : bodies) {
        Watched one{body, {}, world.pose(body).position.z};
        const Pose back = inverseOf(world.pose(body));
        for (int i = 0; i < world.pieceCount(); ++i) {
            if (world.bodyOfPiece(i) != body) continue;
            const Placed placed = world.placed(i);
            const Vec3 half = placed.shape->half;
            std::vector<Vec3> corners = placed.shape->corners;
            if (corners.empty()) {
                for (int k = 0; k < 8; ++k)
                    corners.push_back({k & 1 ? half.x : -half.x, k & 2 ? half.y : -half.y, k & 4 ? half.z : -half.z});
            }
            for (Vec3 corner : corners) {
                one.corners.push_back((back * Pose{placed.position + placed.turn * corner, {}}).position);
            }
        }
        all.push_back(one);
    }
    return all;
}

double fastestOf(const World& world, std::vector<Watched>& all, bool isFalling) {
    double fastest = 0;
    for (Watched& one : all) {
        const Pose now = world.pose(one.body), before = world.poseBefore(one.body);
        const Mat3 turnNow = mat3Of(now.turn), turnBefore = mat3Of(before.turn);
        double own = 0;
        if (isFalling) {
            own = length(now.position - before.position) / kStep;
            one.highest = std::max(one.highest, before.position.z);
            const double fallen = one.highest - (before.position.z + now.position.z) / 2;
            own = std::sqrt(std::max(own * own - 2 * kGravity * fallen, 0.0));
        } else {
            for (Vec3 corner : one.corners) {
                own = std::max(own, length(now.position + turnNow * corner - before.position - turnBefore * corner) / kStep);
            }
        }
        fastest = std::max(fastest, own);
    }
    return fastest;
}

std::vector<int> bodiesOf(const ArmInWorld& arm) {
    std::vector<int> bodies = arm.bodyOfLink;
    std::sort(bodies.begin(), bodies.end());
    bodies.erase(std::unique(bodies.begin(), bodies.end()), bodies.end());
    return bodies;
}

int addFloor(World& world) { return world.add(bodyOf(physics::floorBelow(), {}, physicsOf(kTableTop), Motion::Still)); }

bool isCalmAlone(const std::vector<double>& joints, Motion base, bool hasFloor) {
    World world(Settings{{0, 0, -kGravity}, false});
    if (hasFloor) addFloor(world);
    const ArmInWorld arm = addArm(world, armFiles().arm.robot, armFiles().pieces, armFiles().onFloor, joints, kArmMotors, base);
    std::vector<Watched> watched = watch(world, bodiesOf(arm));
    for (long i = stepsIn(1.5); i > 0; --i) {
        world.step();
        if (fastestOf(world, watched, false) > kThrown / 2) return false;
    }
    return true;
}

struct Look {
    bool prints = false;
    double seconds = 1.5;
};

class Falling {
public:
    Falling(const World& world, const ArmInWorld& arm, const std::vector<double>& joints) : world_(world) {
        const Robot& robot = armFiles().arm.robot;
        const std::vector<Mat4> poses = forwardKinematics(robot, joints);
        for (size_t link = 0; link < robot.links.size(); ++link) {
            if (robot.links[link].mass.kg <= 0) continue;
            const Pose at = armFiles().onFloor * physics::poseOf(poses[link]);
            links_.push_back({arm.bodyOfLink[link], inverseOf(world.pose(arm.bodyOfLink[link])) * at, robot.links[link].mass});
            kg_ += robot.links[link].mass.kg;
        }
    }

    double speedBeyondIt() {
        double moving = 0, height = 0;
        for (const Link& link : links_) {
            const Pose now = world_.pose(link.body) * link.inBody, before = world_.poseBefore(link.body) * link.inBody;
            const Vec3 centre = now.position + mat3Of(now.turn) * link.mass.centre;
            const Vec3 velocity = (centre - before.position - mat3Of(before.turn) * link.mass.centre) * (1 / kStep);
            const Vec3 spin = intoAxesOf(mat3Of(now.turn), world_.spin(link.body));
            moving += (link.mass.kg * dot(velocity, velocity) + dot(spin, link.mass.inertia * spin)) / 2;
            height += link.mass.kg * kGravity * centre.z;
        }
        highest_ = std::max(highest_, height);
        return std::sqrt(2 * std::max(moving - (highest_ - height), 0.0) / kg_);
    }

private:
    struct Link {
        int body;
        Pose inBody;
        physics::Mass mass;
    };
    const World& world_;
    std::vector<Link> links_;
    double kg_ = 0, highest_ = -1e300;
};

Outcome judged(World& world, const std::vector<int>& armBodies, const std::vector<int>& things, const Look& look,
               Falling* falling = nullptr) {
    std::vector<Watched> watchedArm = watch(world, armBodies), watchedThings = watch(world, things);
    const auto isIn = [&](int body) { return std::count(armBodies.begin(), armBodies.end(), body) > 0; };
    bool isInItself = false;
    Outcome outcome;
    for (long i = 0; i < stepsIn(look.seconds); ++i) {
        world.step();
        for (const Touch& touch : i > 0 ? std::vector<Touch>{} : world.touches()) {
            isInItself |= touch.gapMetres < -0.002 && isIn(touch.bodyA) && isIn(touch.bodyB);
        }
        const double arm = falling ? falling->speedBeyondIt() : fastestOf(world, watchedArm, false),
                     thing = fastestOf(world, watchedThings, true);
        outcome.value = std::max(outcome.value, arm);
        outcome.other = std::max(outcome.other, thing);
        if (look.prints) {
            std::printf("%4ld arm %8.4f thing %8.4f gap %8.2f mm", i, arm, thing,
                        things.empty() ? 0 : gapBetween(world, armBodies, things) * 1000);
            for (const Touch& touch : world.touches()) {
                std::printf("  %d-%d %.2f mm %.0f N", touch.bodyA, touch.bodyB, touch.gapMetres * 1000, touch.forceNewtons);
            }
            std::printf("\n");
        }
    }
    outcome.count = !(outcome.value <= kThrown);
    if (things.empty()) outcome.inside = isInItself;
    if (!things.empty()) outcome.inside = gapBetween(world, armBodies, things) < -0.002;
    return outcome;
}

const PartMaterial* const kMadeOf[] = {&kPlastic, &kWood, &kMetal, &kRubber, &kIce};

Outcome armInBox(int seed, bool isAnchored, bool isBoxAnchored, bool isShallow, const Look& look) {
    Random random(77000 + seed * 101);
    for (int i = 0; i < 10; ++i) random.next();
    const Motion base = isAnchored ? Motion::Still : Motion::Free;
    std::vector<double> joints;
    do joints = randomJoints(random);
    while (lowestOfLinks(joints) < 0.002 || !isCalmAlone(joints, base, true));
    while (true) {
        World world(Settings{{0, 0, -kGravity}, true});
        addFloor(world);
        const ArmInWorld arm = addArm(world, armFiles().arm.robot, armFiles().pieces, armFiles().onFloor, joints, kArmMotors, base);
        const std::vector<int> armBodies = bodiesOf(arm);
        const Vec3 size{random.between(0.02, 0.15), random.between(0.02, 0.15), random.between(0.02, 0.15)};
        const int piece = static_cast<int>(random.between(1, world.pieceCount()));
        const Vec3 near = world.placed(piece).position + random.direction() * random.between(0, 0.05);
        const bool stands = random.next() < 0.5;
        const Quat turn = stands ? turnAlong({0, 0, random.between(0, 2 * M_PI)}) : randomTurn(random);
        const ShapePtr shape = random.next() < 0.6   ? box(size)
                               : random.next() < 0.5 ? cylinder({size.x, size.x, size.z})
                                                     : ball({size.x, size.x, size.x});
        Pose at{near, turn};
        const Placed placed{shape.get(), at.position, mat3Of(turn)};
        const double lowest = placed.farthest({0, 0, -1}).z;
        if (stands) at.position.z -= lowest;
        if (!stands && lowest < 0) at.position.z -= lowest;
        const int thing = world.add(bodyOf(shape, at, physicsOf(*kMadeOf[static_cast<int>(random.between(0, 5))]),
                                           isBoxAnchored ? Motion::Still : Motion::Free));
        const double gap = gapBetween(world, armBodies, {thing});
        if (isShallow ? gap > -0.0002 || gap < -0.002 : gap > -0.002) continue;
        if (isAnchored && isBoxAnchored && gapBetween(world, {arm.base}, {thing}) < 0) continue;
        world.letPassUntilApart(arm.base);
        if (look.prints)
            std::printf("box %.0f x %.0f x %.0f mm, kind %d, %.1f mm deep\n", size.x * 1000, size.y * 1000, size.z * 1000,
                        static_cast<int>(shape->kind), gap * -1000);
        return judged(world, armBodies, {thing}, look);
    }
}

Outcome armInTable(int seed, bool isAnchored, bool isSlab, const Look& look) {
    Random random(99000 + seed * 103);
    for (int i = 0; i < 10; ++i) random.next();
    std::vector<double> joints;
    double lowest;
    do {
        joints = randomJoints(random);
        lowest = lowestOfLinks(joints);
    } while (lowest > -0.001 || lowest < -0.03 || !isCalmAlone(joints, Motion::Still, false));
    World world(Settings{{0, 0, -kGravity}, true});
    if (isSlab) world.add(bodyOf(physics::table({1.2, 1.2, 0.03}, 0.03), {{0, 0, -0.015}, {}}, physicsOf(kTableTop), Motion::Still));
    if (!isSlab) addFloor(world);
    const ArmInWorld arm = addArm(world, armFiles().arm.robot, armFiles().pieces, armFiles().onFloor, joints, kArmMotors,
                                  isAnchored ? Motion::Still : Motion::Free);
    world.letPassUntilApart(arm.base);
    if (look.prints) {
        std::printf("%.1f mm deep, joints", lowest * -1000);
        for (double joint : joints) std::printf(" %.4f", joint);
        std::printf("\n");
    }
    Falling falling(world, arm, joints);
    return judged(world, bodiesOf(arm), {}, look, isAnchored ? nullptr : &falling);
}

Outcome drivenDown(int seed) {
    Random random(66000 + seed * 113);
    for (int i = 0; i < 10; ++i) random.next();
    std::vector<double> joints, goals;
    double lowest;
    do {
        joints = randomJoints(random);
        lowest = lowestOfLinks(joints);
    } while (lowest > -0.0002 || lowest < -0.004 || !isCalmAlone(joints, Motion::Still, false));
    do goals = randomJoints(random);
    while (lowestOfLinks(goals) > -0.03);
    World world(Settings{{0, 0, -kGravity}, true});
    addFloor(world);
    const ArmInWorld arm = addArm(world, armFiles().arm.robot, armFiles().pieces, armFiles().onFloor, joints, kArmMotors, Motion::Still);
    world.letPassUntilApart(arm.base);
    std::vector<int> links = bodiesOf(arm);
    links.erase(std::find(links.begin(), links.end(), arm.base));
    Outcome outcome;
    const long steps = stepsIn(2);
    for (long i = 0; i < steps; ++i) {
        for (size_t joint = 0; joint < joints.size(); ++joint) {
            const double share = std::min(1.0, 2.0 * i / steps);
            if (arm.hingeOfJoint[joint] >= 0)
                world.setGoal(arm.hingeOfJoint[joint], {joints[joint] + (goals[joint] - joints[joint]) * share, 0});
        }
        world.step();
        if (i > steps / 4 && i % 8 == 0) outcome.value = std::max(outcome.value, gapBetween(world, links, {0}) * -1000);
    }
    outcome.count = outcome.value > 2;
    outcome.inside = outcome.value > 5;
    return outcome;
}

Outcome threeArms(int seed, bool isAnchored, const Look& look) {
    Random random(55000 + seed * 107);
    for (int i = 0; i < 10; ++i) random.next();
    const Motion base = isAnchored ? Motion::Still : Motion::Free;
    while (true) {
        World world(Settings{{0, 0, -kGravity}, true});
        addFloor(world);
        std::vector<ArmInWorld> arms;
        std::vector<int> all;
        for (int k = 0; k < 3; ++k) {
            std::vector<double> joints;
            do joints = randomJoints(random);
            while (lowestOfLinks(joints) < 0.002 || !isCalmAlone(joints, base, true));
            const double around = random.between(0, 2 * M_PI), far = k == 0 ? 0 : random.between(0, 0.12);
            const Pose at =
                Pose{{far * std::cos(around), far * std::sin(around), 0}, turnAlong({0, 0, random.between(0, 2 * M_PI)})} *
                armFiles().onFloor;
            arms.push_back(addArm(world, armFiles().arm.robot, armFiles().pieces, at, joints, kArmMotors, base));
            const std::vector<int> own = bodiesOf(arms.back());
            all.insert(all.end(), own.begin(), own.end());
        }
        int inside = 0;
        for (int k = 0; k < 3; ++k) inside += gapBetween(world, bodiesOf(arms[k]), bodiesOf(arms[(k + 1) % 3])) < -0.0001;
        if (inside < 2) continue;
        for (const ArmInWorld& arm : arms) world.letPassUntilApart(arm.base);
        return judged(world, all, {}, look);
    }
}

Outcome lidShuts(int seed, double speed, bool isFrameAnchored, const Look& look) {
    Random random(33000 + seed * 109);
    for (int i = 0; i < 10; ++i) random.next();
    while (true) {
        const Vec3 size{random.between(0.08, 0.2), random.between(0.08, 0.2), random.between(0.05, 0.15)};
        const double wall = random.between(0.003, 0.01);
        const OpenableForm form = formOf(physics::OpenableKind::BoxWithLid, size, wall);
        const Openable plan = physics::openable(form, physicsOf(*kMadeOf[static_cast<int>(random.between(0, 3))]));
        World world(Settings{{0, 0, -kGravity}, true});
        addFloor(world);
        BodyPlan frame = plan.frame;
        frame.motion = isFrameAnchored ? Motion::Still : Motion::Free;
        frame.pose = {{0, 0, size.z / 2}, {}};
        HingePlan hinge = plan.hinge;
        hinge.bodyA = world.add(frame);
        hinge.bodyB = world.add(plan.moving);
        hinge.angle = random.between(0.3, 1) * form.highest;
        hinge.speed = -speed / size.x;
        world.addHinge(hinge);
        const double across = random.between(0.008, 0.03), longer = across * random.between(0.5, 2);
        const int kind = static_cast<int>(random.between(0, 3));
        const ShapePtr shape = kind == 0   ? ball({across, across, across})
                               : kind == 1 ? box({across, longer, across})
                                           : cylinder({across, across, longer});
        const double far = random.between(0.15, 0.95) * size.x, up = random.between(-0.3, 1) * hinge.angle;
        const Pose at{
            Vec3{size.x / 2 - far * std::cos(up), random.between(-0.45, 0.45) * size.y, size.z - wall + far * std::sin(up)},
            randomTurn(random)};
        const int thing = world.add(bodyOf(shape, at, physicsOf(*kMadeOf[static_cast<int>(random.between(0, 5))])));
        const Pose lidAtStart = inverseOf(world.pose(hinge.bodyB)) * at;
        if (gapBetween(world, {thing}, {0, hinge.bodyA, hinge.bodyB}) < 0.001 || lidAtStart.position.z > form.front.at.position.z) continue;
        const auto inLid = [&] { return (inverseOf(world.pose(hinge.bodyB)) * world.pose(thing)).position - form.front.at.position; };
        Vec3 before = inLid();
        Outcome outcome;
        for (long i = 0; i < stepsIn(0.5); ++i) {
            world.step();
            const Vec3 now = inLid();
            if (look.prints && i < 60) {
                std::printf(
                    "%3ld lid %8.4f at %8.3f, thing in lid %7.2f %7.2f %7.2f mm, gap to lid %6.2f, to frame %6.2f, v %6.2f\n", i,
                    world.angle(0), world.turningSpeed(0), now.x * 1000, now.y * 1000, now.z * 1000,
                    gapBetween(world, {thing}, {hinge.bodyB}) * 1000, gapBetween(world, {thing}, {hinge.bodyA}) * 1000,
                    length(world.velocity(thing)));
            }
            if (before.z < 0 && now.z >= 0) {
                const Vec3 there = before + (now - before) * (before.z / (before.z - now.z));
                const bool isThrough = std::fabs(there.x) < size.x / 2 - 0.001 && std::fabs(there.y) < size.y / 2 - 0.001;
                if (isThrough) outcome.count = 1;
            }
            outcome.value = std::max(outcome.value, -gapBetween(world, {thing}, {hinge.bodyB}) * 1000);
            outcome.other = std::max(outcome.other, length(world.velocity(thing)));
            before = now;
        }
        outcome.inside = gapBetween(world, {thing}, {hinge.bodyA, hinge.bodyB}) < -0.002;
        return outcome;
    }
}

Outcome gripsBlock(int seed, double metresInJaw, bool isInBoth, const Look& look) {
    Random random(22000 + seed * 127);
    for (int i = 0; i < 10; ++i) random.next();
    const Arm& model = armFiles().arm;
    const int jaw = model.jointMaps[kGripper].modelJoint;
    const std::vector<double> held = modelJointsFor(model, poseFromDegrees({0, 0, 20, 70, 0, 0.35}));
    const std::vector<double> raised = modelJointsFor(model, poseFromDegrees({0, -15, 20, 85, 0, 0.35}));
    while (true) {
        std::vector<double> joints = held;
        const double side = random.between(0.015, 0.04), inFinger = isInBoth ? metresInJaw : -0.001;
        const Pose gripper = armFiles().onFloor * physics::poseOf(forwardKinematics(model.robot, joints)[model.gripperLink]);
        const Vec3 innerSideOfFinger{-0.0085, random.between(-0.003, 0.003), random.between(-0.094, -0.085)};
        const Pose at = gripper * Pose{innerSideOfFinger + Vec3{side / 2 - inFinger, 0, 0}, {}};
        const Vec3 across = mat3Of(gripper.turn).x;
        const Pose placed{at.position, turnAlong({0, 0, std::atan2(across.y, across.x) + random.between(-0.05, 0.05)})};
        const physics::Material material = physicsOf(*kMadeOf[static_cast<int>(random.between(0, 4))]);
        const auto deepInJaw = [&](double angle) {
            joints[jaw] = angle;
            World world(Settings{{0, 0, -kGravity}, true});
            const ArmInWorld arm = addArm(world, model.robot, armFiles().pieces, armFiles().onFloor, joints, kArmMotors, Motion::Still);
            const int block = world.add(bodyOf(box({side, side, side}), placed, material));
            return -gapBetween(world, {arm.bodyOfLink[model.robot.joints[jaw].child]}, {block});
        };
        double shut = model.robot.joints[jaw].lower, open = 1.4;
        if (deepInJaw(open) > metresInJaw || deepInJaw(shut) < metresInJaw) continue;
        for (int i = 0; i < 30; ++i) (deepInJaw((shut + open) / 2) > metresInJaw ? shut : open) = (shut + open) / 2;
        joints[jaw] = open;
        World world(Settings{{0, 0, -kGravity}, true});
        addFloor(world);
        const double top = placed.position.z - side / 2;
        world.add(bodyOf(box({0.01, 0.01, top}), {{placed.position.x, placed.position.y, top / 2}, placed.turn}, physicsOf(kWood),
                         Motion::Still));
        const ArmInWorld arm = addArm(world, model.robot, armFiles().pieces, armFiles().onFloor, joints, kArmMotors, Motion::Still);
        const int block = world.add(bodyOf(box({side, side, side}), placed, material));
        world.letPassUntilApart(arm.base);
        std::vector<Watched> watched = watch(world, {block});
        Outcome outcome;
        const std::vector<double> first = joints;
        for (long i = 0; i < stepsIn(4); ++i) {
            const double seconds = i * kStep, up = std::clamp(seconds - 1.5, 0.0, 1.0), closed = std::min(seconds * 1.5, 1.0);
            for (size_t joint = 0; joint < joints.size(); ++joint) {
                const double end = static_cast<int>(joint) == jaw ? first[joint] : raised[joint];
                joints[joint] = first[joint] + (end - first[joint]) * up;
            }
            joints[jaw] = first[jaw] + (model.robot.joints[jaw].lower - first[jaw]) * closed;
            for (size_t joint = 0; joint < joints.size(); ++joint) {
                if (arm.hingeOfJoint[joint] >= 0) world.setGoal(arm.hingeOfJoint[joint], {joints[joint], 0});
            }
            world.step();
            if (seconds < 0.5) {
                outcome.value = std::max(outcome.value, fastestOf(world, watched, false));
                outcome.other = std::max(outcome.other, fastestOf(world, watched, true));
            }
            if (look.prints && i % (i < 24 ? 1 : 24) == 0) {
                const Vec3 now = world.pose(block).position;
                std::printf("%4ld block %7.2f %7.2f %7.2f mm, jaw %7.4f, to arm %6.2f mm", i, (now.x - placed.position.x) * 1000,
                            (now.y - placed.position.y) * 1000, (now.z - placed.position.z) * 1000,
                            world.angle(arm.hingeOfJoint[jaw]), gapBetween(world, bodiesOf(arm), {block}) * 1000);
                for (const Touch& touch : world.touches()) {
                    if (touch.bodyA == block || touch.bodyB == block)
                        std::printf("  %d-%d %.2f mm %.1f N", touch.bodyA, touch.bodyB, touch.gapMetres * 1000,
                                    touch.forceNewtons);
                }
                std::printf("\n");
            }
        }
        outcome.count = world.pose(block).position.z < placed.position.z + 0.01;
        outcome.inside = gapBetween(world, bodiesOf(arm), {block}) < -0.002;
        return outcome;
    }
}

int usage() {
    std::printf(
        "odd_starts box SHAPE SPEED [boxes]\nodd_starts "
        "armbox|armboxstill|armboxshallow|loosebox|looseboxstill|looseboxshallow|table|slab|loosetable|looseslab|driven|arms|"
        "loosearms|lid SPEED|looselid SPEED|grip MM|gripboth MM [count] [first] [look]\n");
    return 1;
}

}

int main(int argc, char** argv) {
    if (argc < 2) return usage();
    const std::string what = argv[1];
    armFiles();
    const auto argument = [&](int i, double otherwise) { return argc > i ? std::atof(argv[i]) : otherwise; };
    const auto start = std::chrono::steady_clock::now();
    if (what == "box") {
        if (argc < 4) return usage();
        const ShapePtr shape = thinShape(argv[2]);
        const double speed = std::atof(argv[3]);
        const int count = static_cast<int>(argument(4, 250)), first = static_cast<int>(argument(5, 0));
        say(std::string("box ") + argv[2] + " " + argv[3] + " m/s",
            runAll(first, count, [&](int seed) { return closedBox(shape, speed, seed); }), first, 4);
    } else {
        const bool isLid = what == "lid" || what == "looselid", isGrip = what == "grip" || what == "gripboth";
        const int after = isLid || isGrip ? 3 : 2;
        const double speed = isLid || isGrip ? argument(2, 5) : 0;
        const int count = static_cast<int>(argument(after, 200)), first = static_cast<int>(argument(after + 1, 0));
        Look look;
        look.prints = argc > after + 2;
        const std::function<Outcome(int)> run = [&](int seed) {
            if (what == "armbox") return armInBox(seed, true, false, false, look);
            if (what == "armboxstill") return armInBox(seed, true, true, false, look);
            if (what == "loosebox") return armInBox(seed, false, false, false, look);
            if (what == "looseboxstill") return armInBox(seed, false, true, false, look);
            if (what == "armboxshallow") return armInBox(seed, true, false, true, look);
            if (what == "looseboxshallow") return armInBox(seed, false, false, true, look);
            if (what == "looseslab") return armInTable(seed, false, true, look);
            if (what == "table") return armInTable(seed, true, false, look);
            if (what == "slab") return armInTable(seed, true, true, look);
            if (what == "loosetable") return armInTable(seed, false, false, look);
            if (what == "driven") return drivenDown(seed);
            if (isGrip) return gripsBlock(seed, speed / 1000, what == "gripboth", look);
            if (what == "arms") return threeArms(seed, true, look);
            if (what == "loosearms") return threeArms(seed, false, look);
            return lidShuts(seed, speed, what == "lid", look);
        };
        say(what + (isLid ? " " + number(speed) + " m/s" : isGrip ? " " + number(speed) + " mm" : ""), runAll(first, count, run), first, 1);
    }
    std::printf("in %.1f s\n", secondsSince(start));
    return 0;
}
