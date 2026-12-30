
#include "part_touches_tests.h"

#include <cstring>
#include <functional>

#include "app/scene_physics.h"
#include "kinematics.h"
#include "scene_with_arm.h"

namespace {
const double kPictureSeconds = 1.0 / 60;
const double kGravity = kEarth.metresPerSecond2;
const Vec3 kFromAbove{0.3, -0.9, 0.8};
const int kSlopeId = 1;

Vec3 cube(double side) { return {side, side, side}; }

Part partOf(int id, PartShape shape, Vec3 sizeMetres, Vec3 at, const PartMaterial& material = kPlastic) {
    Part part;
    part.id = id;
    part.name = "part " + std::to_string(id);
    part.shape = shape;
    part.sizeMetres = sizeMetres;
    part.xMetres = at.x;
    part.yMetres = at.y;
    part.upMetres = at.z;
    makeOf(part, material);
    return part;
}

Part anchored(Part part) {
    part.isAnchored = true;
    return part;
}

struct BlockOnSlope {
    Part plate, block;
};
BlockOnSlope blockOnSlopeOf(double degrees, const PartMaterial& plateMaterial, const PartMaterial& ofBlock) {
    BlockOnSlope slope{anchored(partOf(kSlopeId, PartShape::Box, {0.8, 0.3, 0.04}, {}, plateMaterial)), partOf(2, PartShape::Box, {0.05, 0.05, 0.03}, {}, ofBlock)};
    slope.plate.turnDegrees = slope.block.turnDegrees = {0, degrees, 0};
    slope.plate.upMetres = 0.3 - reachMetres(slope.plate, {0, 0, -1});
    const Vec3 at = transformPoint(worldFromPart(slope.plate, 0), {-0.2, 0, 0.02 + 0.015});
    slope.block.xMetres = at.x;
    slope.block.upMetres = at.z - reachMetres(slope.block, {0, 0, -1});
    return slope;
}

void letTimePass(ScenePhysics& physics, double seconds) {
    for (long picture = std::lround(seconds / kPictureSeconds); picture > 0; --picture) physics.letTimePass(kPictureSeconds);
}

bool involves(int part, const PartTouch& touch) { return touch.presser == part || touch.pressed == part; }

Vec3 netForceOn(int part, const std::vector<PartTouch>& touches) {
    Vec3 sum;
    for (const PartTouch& touch : touches) {
        if (touch.pressed == part) sum = sum + touch.pushNewtons;
        if (touch.presser == part) sum = sum - touch.pushNewtons;
    }
    return sum;
}

double totalPressingNewtons(int part, const std::vector<PartTouch>& touches) {
    double sum = 0;
    for (const Presser& presser : pressersOf(part, touches)) sum += presser.newtons;
    return sum;
}

std::string words(const std::vector<PartTouch>& touches) {
    std::string said;
    for (const PartTouch& touch : touches) {
        said += "[" + number(touch.presser) + "+" + number(touch.pressed) + " " + number(touch.pressNewtons) + " N, " + number(touch.nearSliding) + " " +
                wordsFor(touch.hold) + " at " + words(touch.at) + "] ";
    }
    return said;
}

bool isSame(const std::vector<PartTouch>& a, const std::vector<PartTouch>& b) {
    const auto same = [](const PartTouch& x, const PartTouch& y) {
        return x.presser == y.presser && x.pressed == y.pressed && length(x.at - y.at) == 0 && length(x.pushNewtons - y.pushNewtons) == 0 &&
               x.pressNewtons == y.pressNewtons && x.nearSliding == y.nearSliding && x.hold == y.hold && x.isBehind == y.isBehind;
    };
    return std::equal(a.begin(), a.end(), b.begin(), b.end(), same);
}

const SceneWithArm& startScene() {
    static const SceneWithArm once(false);
    return once;
}

double weightNewtonsOf(int part, const SceneLayout& layout, const std::vector<double>& armJoints = {}) {
    const SceneBodies bodies = bodiesOf(layout, armJoints);
    double kilograms = 0;
    for (int body = 0; body < bodies.world.bodyCount(); ++body) {
        if (bodies.ownerOfBody[body].partId == part) kilograms += bodies.world.massKg(body);
    }
    return kilograms * layout.gravityMetresPerSecond2;
}

void testWeights() {
    test("touches: a thing of any shape that rests is pushed up by just its weight, on Earth and on the Moon, under its middle");
    const std::pair<PartShape, Vec3> shapes[] = {{PartShape::Box, {0.05, 0.03, 0.04}},      {PartShape::Ball, cube(0.04)},
                                                 {PartShape::Cylinder, {0.04, 0.04, 0.06}}, {PartShape::Cup, {0.06, 0.06, 0.07}},
                                                 {PartShape::Bin, {0.12, 0.1, 0.05}},       {PartShape::CabinetWithDrawer, {0.12, 0.12, 0.10}}};
    for (const double gravity : {kEarth.metresPerSecond2, 1.6}) {
        for (const auto& [shape, size] : shapes) {
            for (const PartMaterial& material : {kPlastic, kMetal}) {
                const SceneLayout layout{0, {partOf(1, shape, size, {0.1, 0.05, 0.001}, material)}, gravity};
                ScenePhysics physics;
                physics.play(layout);
                letTimePass(physics, 2);
                const std::vector<PartTouch> touches = physics.touchesSeenFrom(kFromAbove);
                const double weight = weightNewtonsOf(1, layout);
                CHECK_MSG(touches.size() == 1, words(touches));
                CHECK_NEAR(netForceOn(1, touches).z / weight, 1, 0.01);
                CHECK_NEAR(totalPressingNewtons(1, touches) / weight, 1, 0.01);
                CHECK_MSG(std::hypot(netForceOn(1, touches).x, netForceOn(1, touches).y) < 0.01 * weight, words(netForceOn(1, touches)));
                const bool restsEvenly = shape != PartShape::CabinetWithDrawer;  // Its front has a handle.
                for (const PartTouch& touch : touches) {
                    CHECK(touch.hold == Hold::Holds && touch.nearSliding < 0.05);
                    if (restsEvenly) CHECK_VEC(touch.at, Vec3({0.1, 0.05, 0}), 0.0015);
                }
            }
        }
    }

    test("touches: in a tower each thing is pressed by all that is on it, and each presses the one below it");
    SceneLayout tower{0, {}, kGravity};
    const PartMaterial materials[] = {kMetal, kWood, kPlastic, kRubber};
    double weights[4], above = 0;
    for (int i = 0; i < 4; ++i) {
        tower.parts.push_back(partOf(i + 1, PartShape::Box, {0.05, 0.05, 0.03}, {0, 0, 0.0301 * i}, materials[i]));
        weights[i] = massKg(tower.parts.back()) * kGravity;
    }
    ScenePhysics physics;
    physics.play(tower);
    letTimePass(physics, 3);
    const std::vector<PartTouch> touches = physics.touchesSeenFrom(kFromAbove);
    for (const PartTouch& touch : touches) CHECK_MSG(touch.pressed == touch.presser - 1 && touch.pushNewtons.z < 0, words(touches));
    for (int i = 3; i >= 0; --i) {
        CHECK_NEAR(totalPressingNewtons(i + 1, touches) / (weights[i] + 2 * above), 1, 0.01);
        above += weights[i];
    }
}

SceneLayout heapOf(int count) {
    SceneLayout layout{0, {anchored(partOf(1000, PartShape::Table, {0.6, 0.6, 0.1}, {}, kOak))}, kGravity};
    // Four walls around it, or it would spread out.
    for (int side = 0; side < 4; ++side) {
        const double x = side == 0 ? 0.11 : side == 1 ? -0.11 : 0, y = side == 2 ? 0.11 : side == 3 ? -0.11 : 0;
        layout.parts.push_back(anchored(partOf(1001 + side, PartShape::Box, {x == 0 ? 0.23 : 0.01, y == 0 ? 0.23 : 0.01, 0.12}, {x, y, 0.1})));
    }
    const PartShape shapes[] = {PartShape::Box, PartShape::Cylinder, PartShape::Box, PartShape::Ball};
    const PartMaterial materials[] = {kPlastic, kWood, kMetal};
    Random random(3);
    for (int i = 0; i < count; ++i) {
        const Vec3 at{-0.07 + 0.045 * (i % 4), -0.07 + 0.045 * (i / 4 % 4), 0.12 + 0.05 * (i / 16)};
        Part part = partOf(i + 1, shapes[i % 4], cube(0.034), at, materials[i % 3]);
        if (part.shape == PartShape::Box) part.sizeMetres = {0.034, 0.026, 0.030};
        part.turnDegrees = {random.between(-45, 45), random.between(-45, 45), random.between(-180, 180)};
        layout.parts.push_back(part);
    }
    return layout;
}

void testHeap() {
    test("touches: in a heap at rest what presses on each thing holds up just its weight, and goes on doing so while it sleeps");
    const SceneLayout layout = heapOf(40);
    ScenePhysics physics;
    physics.play(layout);
    letTimePass(physics, 12);
    const std::vector<PartTouch> touches = physics.touchesSeenFrom(kFromAbove);
    CHECK_MSG(touches.size() > 60, number(touches.size()));
    int off = 0, sliding = 0;
    double worst = 0;
    for (int id = 1; id <= 40; ++id) {
        const double weight = massKg(*layout.find(id)) * kGravity;
        const double wrong = length(netForceOn(id, touches) - Vec3{0, 0, weight}) / std::max(totalPressingNewtons(id, touches), weight);
        worst = std::max(worst, wrong);
        off += wrong > 0.01;
    }
    for (const PartTouch& touch : touches) sliding += touch.hold == Hold::Slides;
    CHECK_MSG(off == 0, number(off) + " are not in balance, by up to " + number(worst));
    CHECK_MSG(sliding == 0, number(sliding));
    letTimePass(physics, 5);
    CHECK(isSame(physics.touchesSeenFrom(kFromAbove), touches));
}

void testSliding() {
    test("touches: a block on a slope nears sliding as the slope's tangent over the friction, and slides from the angle where that is 1");
    const std::pair<PartMaterial, PartMaterial> pairs[] = {{kPlastic, kPlastic}, {kWood, kMetal}, {kRubber, kWood}, {kPlastic, kIce}};
    for (const auto& [plate, block] : pairs) {
        const double friction = std::sqrt(plate.friction * block.friction);
        const double slidesAt = std::atan(friction) / kRadiansPerDegree;
        for (const double off : {-0.9 * slidesAt, -0.5 * slidesAt, -0.5, 0.5, 5.0}) {
            const double angle = (slidesAt + off) * kRadiansPerDegree;
            const BlockOnSlope slope = blockOnSlopeOf(slidesAt + off, plate, block);
            const SceneLayout layout{0, {slope.plate, slope.block}, kGravity};
            ScenePhysics physics;
            physics.play(layout);
            letTimePass(physics, 0.4);
            const std::vector<PartTouch> touches = physics.touchesSeenFrom(kFromAbove);
            const std::string which = std::string(block.name) + " on " + plate.name + " at " + number(slidesAt + off) + " degrees: " + words(touches);
            CHECK_MSG(touches.size() == 1, which);
            if (touches.size() != 1) continue;
            const double weight = massKg(slope.block) * kGravity;
            CHECK_MSG(std::fabs(touches[0].pressNewtons / (weight * std::cos(angle)) - 1) < 0.01, which);
            CHECK_MSG(std::fabs(touches[0].nearSliding - std::min(std::tan(angle) / friction, 1.0)) < 0.01, which);
            CHECK_MSG((touches[0].hold == Hold::Slides) == (off > 0), which);
            CHECK_MSG(pressersOf(2, touches).front().hold == touches[0].hold, which);
        }
    }

    test("touches: a block that spins where it stands slides, and a ball that rolls does not");
    const auto touchesOfSpinningBlock = [&](const PartMaterial& material) {
        physics::World world({{0, 0, -kGravity}});
        world.add(physics::bodyOf(physics::floorBelow(), {}, physicsOf(material), physics::Motion::Still));
        physics::BodyPlan plan = physics::bodyOf(physics::box({0.05, 0.05, 0.03}), {{0, 0, 0.015}, {}}, physicsOf(material));
        plan.spin = {0, 0, 40};
        world.add(plan);
        for (int step = 0; step < 24; ++step) world.step();
        return touchesOf(world, {{}, {1, BodyOwner::Kind::Loose}}, {world, kFromAbove});
    };
    const std::vector<PartTouch> spins = touchesOfSpinningBlock(kPlastic);
    CHECK_MSG(spins.size() == 1 && spins[0].hold == Hold::Slides && spins[0].nearSliding > 0.95, words(spins));
    CHECK_MSG(length(spins[0].pushNewtons + Vec3{0, 0, spins[0].pressNewtons}) < 0.02 * spins[0].pressNewtons, words(spins[0].pushNewtons));
    BlockOnSlope slope = blockOnSlopeOf(8, kPlastic, kPlastic);
    slope.block.shape = PartShape::Ball;
    slope.block.sizeMetres = cube(0.03);
    ScenePhysics physics;
    physics.play({0, {slope.plate, slope.block}, kGravity});
    letTimePass(physics, 0.6);
    const std::vector<PartTouch> rolls = physics.touchesSeenFrom(kFromAbove);
    CHECK_MSG(rolls.size() == 1 && rolls[0].hold == Hold::Holds, words(rolls));
    CHECK(length(positionOf(physics.moved().at(2)) - positionOf(worldFromPart(slope.block, 0))) > 0.05);
}

struct RaisedBlock {
    static constexpr int kBlockId = 10;
    SceneLayout layout = startScene().layout;
    ScenePhysics physics;

    RaisedBlock(double side, const PartMaterial& material) {
        const Arm& arm = startScene().arm;
        Part& robot = layout.parts[0];
        robot.isAnchored = true;
        const Pose kLow{0, 0, 20, 70, 0, 0.35}, kHigh{0, -15, 20, 85, 0, 0.35};
        std::vector<double> joints = startScene().joints(kLow), high = startScene().joints(kHigh);
        const Mat4 gripper = worldFromPart(robot, layout.floorZ) * forwardKinematics(arm.robot, joints)[arm.gripperLink];
        const Vec3 kInnerSideOfFixedFingertip{-0.0085, 0, -0.092};  // Near the tip of the one that does not move, in the gripper's axes.
        const Vec3 middle = transformPoint(gripper, kInnerSideOfFixedFingertip + Vec3{side / 2 + 0.001, 0, 0});
        Part block = partOf(kBlockId, PartShape::Box, cube(side), {middle.x, middle.y, middle.z - side / 2 - layout.floorZ}, material);
        const Vec3 across = transformPoint(gripper, {1, 0, 0}) - transformPoint(gripper, {});
        block.turnDegrees.z = std::atan2(across.y, across.x) / kRadiansPerDegree;
        const double top = block.upMetres - kNewTableMetres.z;
        layout.parts.push_back(block);
        layout.parts.push_back(anchored(partOf(kBlockId + 1, PartShape::Box, {0.01, 0.01, top}, {middle.x, middle.y, kNewTableMetres.z})));
        physics.leadArm({joints, false});
        physics.play(layout);
        const int jaw = arm.jointMaps[kGripper].modelJoint;
        const std::vector<double> low = joints;
        for (int picture = 0; picture < 240; ++picture) {
            const double raised = std::clamp((picture - 90) / 60.0, 0.0, 1.0), shut = std::min(picture / 40.0, 1.0);
            for (size_t k = 0; k < joints.size(); ++k) joints[k] = low[k] + (high[k] - low[k]) * raised;
            joints[jaw] = low[jaw] + (arm.robot.joints[jaw].lower - low[jaw]) * shut;
            physics.leadArm({joints, false});
            physics.letTimePass(kPictureSeconds);
        }
    }
};

void testGrip() {
    test("touches: both fingers press alike on a block that the gripper holds, and what they do together carries its weight");
    for (const double side : {0.02, 0.03}) {
        for (const PartMaterial& material : {kWood, kRubber}) {
            RaisedBlock grip(side, material);
            const Part& block = grip.layout.parts[grip.layout.parts.size() - 2];
            const std::string which = number(side) + " m of " + material.name + ": ";
            const Vec3 held = positionOf(grip.physics.moved().at(RaisedBlock::kBlockId)), stood = positionOf(worldFromPart(block, grip.layout.floorZ));
            CHECK_MSG(held.z > stood.z + 0.01, which + words(stood) + " to " + words(held));
            const std::vector<PartTouch> touches = grip.physics.touchesSeenFrom(kFromAbove);
            std::vector<PartTouch> ofBlock;
            for (const PartTouch& touch : touches) {
                if (involves(RaisedBlock::kBlockId, touch)) ofBlock.push_back(touch);
            }
            CHECK_MSG(ofBlock.size() == 2, which + words(ofBlock));
            if (ofBlock.size() != 2) continue;
            const double weight = massKg(block) * kGravity;
            CHECK_MSG(std::fabs(length(ofBlock[0].pushNewtons) / length(ofBlock[1].pushNewtons) - 1) < 0.01, which + words(ofBlock));
            // The small one leans on an edge of the finger, so there the two do not press in just opposite ways, and friction does the rest.
            // How far it leans is chance: from 18 to 25 mm the two differ by up to 8 %.
            const bool liesFlat = side == 0.03;
            CHECK_MSG(std::fabs(ofBlock[0].pressNewtons / ofBlock[1].pressNewtons - 1) < (liesFlat ? 0.01 : 0.1), which + words(ofBlock));
            CHECK_MSG(ofBlock[0].pressNewtons > 5 * weight, which + words(ofBlock));
            CHECK_MSG(length(netForceOn(RaisedBlock::kBlockId, touches) - Vec3{0, 0, weight}) < 0.01 * weight, which + number(weight) + " N, " + words(netForceOn(RaisedBlock::kBlockId, touches)));
            CHECK_MSG(length(ofBlock[0].at - ofBlock[1].at) > 0.8 * side && length((ofBlock[0].at + ofBlock[1].at) * 0.5 - held) < 0.5 * side, which + words(ofBlock));
            const Vec3 middle = (ofBlock[0].at + ofBlock[1].at) * 0.5;
            for (const PartTouch& touch : ofBlock) {
                CHECK_MSG(touch.pressed == RaisedBlock::kBlockId && dot(touch.pushNewtons, middle - touch.at) > 0, which + "each finger presses inwards " + words(ofBlock));
            }
            const std::vector<Presser> pressers = pressersOf(RaisedBlock::kBlockId, touches);
            CHECK(pressers.size() == 1 && pressers[0].partId == grip.layout.parts[0].id && pressers[0].hold != Hold::Slides);
        }
    }
}

void testSlippingOut() {
    test("touches: a grip nears slipping as the weight of what it holds over what friction at both fingers could bear, and slips where that is 1");
    const double side = 0.03, slippery = 0.02;
    int held = 0, slipped = 0;
    double most = 0;  // The hardest that both fingers together pressed.
    for (const double grams : {20.0, 60.0, 120.0, 180.0, 240.0, 330.0, 450.0}) {
        const PartMaterial material{"slippery", grams / 1000 / (side * side * side), slippery, 0.1, 0.01};
        RaisedBlock grip(side, material);
        const std::vector<PartTouch> touches = grip.physics.touchesSeenFrom(kFromAbove);
        double presses = 0, near = 0;
        for (const PartTouch& touch : touches) {
            if (touch.presser == 1 && touch.pressed == RaisedBlock::kBlockId) {
                presses += touch.pressNewtons;
                near = touch.nearSliding;
            }
        }
        const std::string which = number(grams) + " g: " + words(touches);
        const double friction = std::sqrt(slippery * kPlastic.friction), share = grams / 1000 * kGravity / (friction * presses);
        if (presses == 0) {
            ++slipped;
            CHECK_MSG(grams / 1000 * kGravity / (friction * most) > 0.99, which + number(most));
            continue;
        }
        ++held;
        most = std::max(most, presses);
        // The fingers are never quite parallel, and what they push the block outwards by is for friction to bear as well.
        CHECK_MSG(near > share - 0.005 && near < share + 0.1, which + number(share));
    }
    CHECK_MSG(held == 5 && slipped == 2, number(held) + " held, " + number(slipped) + " slipped");
}

void testLooseArm() {
    test("touches: what pushes a loose arm up is its weight and is right under its middle, at the edge of its base when it tips over, and its weight "
         "again once it lies");
    const SceneLayout layout = onSmallSlab(startScene().layout);
    const Part& arm = layout.parts[0];
    const Mat4 placed = worldFromPart(arm, layout.floorZ);
    const std::vector<double> folded = modelJointsFor(startScene().arm, kFoldedPose);
    const std::vector<double> reaching = startScene().joints({0, -10, -75, -5, 0, 0.3}), stretched = startScene().joints({0, 75, -60, 0, 0, 0.3});
    const Robot& robot = startScene().arm.robot;
    double kilograms = 0;
    for (const Link& link : robot.links) kilograms += link.mass.kg;
    const double weight = kilograms * kGravity;
    const auto centreOfMass = [&](const std::vector<double>& joints) {
        const std::vector<Mat4> links = forwardKinematics(robot, joints);
        Vec3 sum;
        for (size_t i = 0; i < links.size(); ++i) sum = sum + transformPoint(placed * links[i], robot.links[i].mass.centre) * robot.links[i].mass.kg;
        return sum * (1 / kilograms);
    };
    double frontEdgeOfBase = -1e9;
    for (const Vec3& corner : arm.robot->baseOutline) frontEdgeOfBase = std::max(frontEdgeOfBase, transformPoint(placed, corner).x);
    const auto isBalanced = [&](const std::vector<PartTouch>& touches) {
        return length(netForceOn(arm.id, touches) - Vec3{0, 0, weight}) < 0.01 * weight;
    };
    const auto centreOfPressure = [&](const std::vector<PartTouch>& touches) {
        Vec3 sum;
        double newtons = 0;
        for (const PartTouch& touch : touches) {
            if (involves(arm.id, touch) && touch.presser != touch.pressed) {
                sum = sum + touch.at * touch.pressNewtons;
                newtons += touch.pressNewtons;
            }
        }
        return sum * (1 / newtons);
    };

    ScenePhysics physics;
    physics.leadArm({folded, false});
    physics.play(layout);
    letTimePass(physics, 2);
    std::vector<double> led = folded;
    const auto leadTo = [&](const std::vector<double>& to, int pictures, const std::function<bool()>& isDone) {
        const std::vector<double> from = led;
        for (int picture = 1; picture <= pictures && !isDone(); ++picture) {
            for (size_t k = 0; k < led.size(); ++k) led[k] = from[k] + (to[k] - from[k]) * picture / pictures;
            physics.leadArm({led, false});
            physics.letTimePass(kPictureSeconds);
        }
    };
    for (const std::vector<double>* pose : {&folded, &reaching}) {
        leadTo(*pose, 120, [] { return false; });
        letTimePass(physics, 2);
        const std::vector<PartTouch> standing = physics.touchesSeenFrom(kFromAbove);
        CHECK_MSG(isBalanced(standing), number(weight) + " N: " + words(standing));
        // Where the joints are, not where they are led to: they sag a little.
        const Vec3 off = centreOfPressure(standing) - centreOfMass(*physics.armJoints());
        CHECK_MSG(std::hypot(off.x, off.y) < 0.001, words(centreOfPressure(standing)) + " and " + words(centreOfMass(*physics.armJoints())));
    }
    double farthest = -1e9;
    leadTo(stretched, 240, [&] {
        // Its base has not left the table yet by more than a thickness of paper.
        const std::vector<PartTouch> touches = physics.touchesSeenFrom(kFromAbove);
        if (!touches.empty()) farthest = std::max(farthest, centreOfPressure(touches).x);
        const Mat4 now = physics.moved().at(arm.id);
        return now.at(2, 2) < std::cos(3 * kRadiansPerDegree);
    });
    CHECK_MSG(std::fabs(farthest - frontEdgeOfBase) < 0.004, words(Vec3{farthest, frontEdgeOfBase, 0}));
    letTimePass(physics, 6);
    CHECK(physics.tippedOver() == std::vector<int>{arm.id});
    const std::vector<PartTouch> lying = physics.touchesSeenFrom(kFromAbove);
    CHECK_MSG(isBalanced(lying), number(weight) + " N: " + words(lying));
}

void testPlayingAndResetting() {
    test("touches: they stay through Pause, go on with Step, and are gone after Reset");
    BlockOnSlope slope = blockOnSlopeOf(35, kPlastic, kPlastic);
    SceneLayout layout{0, {slope.plate, slope.block, partOf(3, PartShape::Box, cube(0.04), {0.6, 0, 0})}, kGravity};
    ScenePhysics physics;
    CHECK(physics.touchesSeenFrom(kFromAbove).empty());
    physics.play(layout);
    letTimePass(physics, 0.3);
    const std::vector<PartTouch> played = physics.touchesSeenFrom(kFromAbove);
    CHECK_MSG(played.size() == 2, words(played));
    physics.pause();
    physics.letTimePass(1);
    CHECK(isSame(physics.touchesSeenFrom(kFromAbove), played));
    const auto blockTouchX = [&](const std::vector<PartTouch>& touches) {
        for (const PartTouch& touch : touches) {
            if (involves(2, touch)) return touch.at.x;
        }
        return 0.0;
    };
    const double at = positionOf(physics.moved().at(2)).x;
    physics.step(layout);
    const std::vector<PartTouch> stepped = physics.touchesSeenFrom(kFromAbove);
    CHECK_MSG(stepped.size() == 2, words(stepped));
    CHECK_NEAR(blockTouchX(stepped) - blockTouchX(played), positionOf(physics.moved().at(2)).x - at, 0.001);
    CHECK(blockTouchX(stepped) > blockTouchX(played) + 0.005);
    physics.reset();
    CHECK(physics.touchesSeenFrom(kFromAbove).empty());

    test("touches: after a part is deleted those of the others are still told by the right ones");
    layout.parts.erase(layout.parts.begin() + 1);
    physics.play(layout);
    letTimePass(physics, 0.5);
    const std::vector<PartTouch> left = physics.touchesSeenFrom(kFromAbove);
    CHECK_MSG(left.size() == 1 && involves(3, left[0]) && involves(0, left[0]), words(left));
    CHECK(pressersOf(2, left).empty() && pressersOf(kSlopeId, left).empty());

    test("touches: beside the real arm those of the one on screen are gone while physics is paused, as it goes on");
    SceneLayout withBox = startScene().layout;
    withBox.parts.push_back(partOf(10, PartShape::Box, cube(0.04), {0.3, 0.3, kNewTableMetres.z}));
    ScenePhysics besideRealArm;
    besideRealArm.leadArm({modelJointsFor(startScene().arm, kFoldedPose), true});
    besideRealArm.play(withBox);
    letTimePass(besideRealArm, 0.5);
    besideRealArm.pause();
    const std::vector<PartTouch> paused = besideRealArm.touchesSeenFrom(kFromAbove);
    CHECK_MSG(std::none_of(paused.begin(), paused.end(), [&](const PartTouch& touch) { return involves(withBox.parts[0].id, touch); }), words(paused));
    CHECK_MSG(std::count_if(paused.begin(), paused.end(), [](const PartTouch& touch) { return involves(10, touch); }) == 1, words(paused));
}

void testOnlyReads() {
    test("touches: all moves the same to the last bit, whether they are asked for in each picture or never");
    SceneLayout layout = heapOf(24);
    Part robot = startScene().layout.parts[0];
    robot.id = 2000;
    robot.upMetres = 0;
    robot.xMetres = -0.8;
    layout.parts.push_back(robot);
    const std::vector<double> folded = modelJointsFor(startScene().arm, kFoldedPose), ahead = startScene().joints({0, 40, 0, 20, 0, 0.3});
    ScenePhysics looked, alone;
    size_t seen = 0;
    for (ScenePhysics* physics : {&looked, &alone}) {
        physics->leadArm({folded, false});
        physics->play(layout);
    }
    for (int picture = 0; picture < 300; ++picture) {
        for (ScenePhysics* physics : {&looked, &alone}) {
            physics->leadArm({picture < 60 ? folded : ahead, false});
            physics->letTimePass(kPictureSeconds);
        }
        seen += looked.touchesSeenFrom({0.3, 0.01 * picture - 1, 0.8}).size();
    }
    CHECK_MSG(seen > 300 * 20, number(seen));
    CHECK(looked.moved().size() == 25 && *looked.armJoints() == *alone.armJoints());
    for (const auto& [id, place] : looked.moved()) CHECK(std::memcmp(place.m, alone.moved().at(id).m, sizeof place.m) == 0);
}

bool isInside(const Part& part, Vec3 at) {
    const Vec3 own = transformPoint(inverse(worldFromPart(part, 0)), at), half = part.sizeMetres * 0.5;
    if (part.shape == PartShape::Ball) return length(own) < half.x;
    if (std::fabs(own.z) > half.z) return false;
    if (part.shape == PartShape::Cylinder) return std::hypot(own.x, own.y) < half.x;
    return std::fabs(own.x) < half.x && std::fabs(own.y) < half.y;
}

void testSight() {
    test("touches: one is behind something if a third thing is on the line to it from the eye, whatever its shape");
    Random random(11);
    int behind = 0, wrong = 0, tried = 0;
    const PartShape shapes[] = {PartShape::Box, PartShape::Ball, PartShape::Cylinder};
    for (int time = 0; time < 300; ++time) {
        const Part block = partOf(1, PartShape::Box, cube(0.04), {0, 0, 0}, kRubber);
        const Vec3 eye{random.between(-0.4, 0.4), -1, random.between(0.3, 0.8)};
        const Vec3 midway{eye.x / 2 + random.between(-0.15, 0.15), eye.y / 2, eye.z / 2 - 0.1 + random.between(-0.1, 0.1)};
        const double side = random.between(0.05, 0.2);
        Part screen = anchored(partOf(2, shapes[time % 3], cube(side), {midway.x, midway.y, std::max(midway.z, 0.01)}));
        if (screen.shape == PartShape::Box) screen.sizeMetres = {random.between(0.02, 0.3), random.between(0.02, 0.2), random.between(0.02, 0.3)};
        if (screen.shape == PartShape::Cylinder) screen.sizeMetres.z = random.between(0.02, 0.3);
        screen.turnDegrees = {random.between(-180, 180), random.between(-180, 180), random.between(-180, 180)};
        ScenePhysics physics;
        physics.play({0, {block, screen}, kGravity});
        letTimePass(physics, 0.05);
        const std::vector<PartTouch> touches = physics.touchesSeenFrom(eye);
        CHECK_MSG(touches.size() == 1, words(touches));
        if (touches.size() != 1) continue;
        const int kPoints = 4000;
        int inside = 0;
        for (int i = 0; i < kPoints; ++i) inside += isInside(screen, eye + (touches[0].at - eye) * (static_cast<double>(i) / kPoints));
        if (inside > 0 && inside < 8) continue;  // It only grazes it.
        ++tried;
        behind += inside > 0;
        wrong += touches[0].isBehind != (inside > 0);
    }
    CHECK_MSG(wrong == 0, number(wrong) + " of " + number(tried));
    CHECK_MSG(behind > 50 && tried - behind > 50, number(behind) + " of " + number(tried));
}

}

void testPartTouches() {
    testWeights();
    testHeap();
    testSliding();
    testGrip();
    testSlippingOut();
    testLooseArm();
    testPlayingAndResetting();
    testOnlyReads();
    testSight();
}

void printTimeOfTouches() {
    const SceneLayout layout = heapOf(90);
    ScenePhysics physics;
    physics.play(layout);
    letTimePass(physics, 0.5);
    std::vector<double> milliseconds;
    size_t most = 0;
    for (int picture = 0; picture < 600; ++picture) {
        physics.letTimePass(kPictureSeconds);
        const auto start = std::chrono::steady_clock::now();
        const std::vector<PartTouch> touches = physics.touchesSeenFrom(kFromAbove);
        milliseconds.push_back(secondsSince(start) * 1000);
        most = std::max(most, touches.size());
    }
    std::sort(milliseconds.begin(), milliseconds.end());
    std::printf("Touches of a heap of 90 parts, up to %zu: middle %.3f ms, slowest of a hundred %.3f ms, slowest %.3f ms a picture.\n", most,
                milliseconds[milliseconds.size() / 2], milliseconds[milliseconds.size() * 99 / 100], milliseconds.back());
}
