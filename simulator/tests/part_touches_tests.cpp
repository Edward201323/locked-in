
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
const int kSlopeId = 1, kBlockOnSlopeId = 2;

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

BlockOnSlope blockOnSlopeOf(double degrees, const PartMaterial& plateMaterial, const PartMaterial& blockMaterial) {
    BlockOnSlope slope{anchored(partOf(kSlopeId, PartShape::Box, {0.8, 0.3, 0.04}, {}, plateMaterial)),
                       partOf(kBlockOnSlopeId, PartShape::Box, {0.05, 0.05, 0.03}, {}, blockMaterial)};
    const Vec3 downTowardsX{0, degrees, 0};
    slope.plate.turnDegrees = slope.block.turnDegrees = downTowardsX;
    slope.plate.upMetres = 0.3 - reachMetres(slope.plate, {0, 0, -1});
    const Vec3 middleOfBlock = transformPoint(worldFromPart(slope.plate, 0), {-0.2, 0, 0.02 + 0.015});
    slope.block.xMetres = middleOfBlock.x;
    slope.block.upMetres = middleOfBlock.z - reachMetres(slope.block, {0, 0, -1});
    return slope;
}

void letTimePass(ScenePhysics& physics, double seconds) {
    for (long picture = std::lround(seconds / kPictureSeconds); picture > 0; --picture) {
        physics.letTimePass(kPictureSeconds);
    }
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

std::vector<PartTouch> touchesInvolving(int part, const std::vector<PartTouch>& touches) {
    std::vector<PartTouch> ofPart;
    for (const PartTouch& touch : touches) {
        if (involves(part, touch)) ofPart.push_back(touch);
    }
    return ofPart;
}

std::string words(const std::vector<PartTouch>& touches) {
    std::string said;
    for (const PartTouch& touch : touches) {
        said += "[" + number(touch.presser) + "+" + number(touch.pressed) + " " + number(touch.pressNewtons) + " N, " +
                number(touch.nearSliding) + " " + wordsFor(touch.hold) + " at " + words(touch.at) + "] ";
    }
    return said;
}

bool isSame(const std::vector<PartTouch>& a, const std::vector<PartTouch>& b) {
    const auto same = [](const PartTouch& x, const PartTouch& y) {
        return x.presser == y.presser && x.pressed == y.pressed && length(x.at - y.at) == 0 &&
               length(x.pushNewtons - y.pushNewtons) == 0 && x.pressNewtons == y.pressNewtons &&
               x.nearSliding == y.nearSliding && x.hold == y.hold && x.isBehind == y.isBehind;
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

void checkPushedUpByItsWeight(const SceneLayout& layout) {
    ScenePhysics physics;
    physics.play(layout);
    letTimePass(physics, 2);
    const std::vector<PartTouch> touches = physics.touchesSeenFrom(kFromAbove);
    const double weight = weightNewtonsOf(1, layout);
    const Vec3 force = netForceOn(1, touches);
    CHECK_MSG(touches.size() == 1, words(touches));
    CHECK_NEAR(force.z / weight, 1, 0.01);
    CHECK_NEAR(totalPressingNewtons(1, touches) / weight, 1, 0.01);
    CHECK_MSG(std::hypot(force.x, force.y) < 0.01 * weight, words(force));
    const bool handleMovesItsCentre = layout.parts[0].shape == PartShape::CabinetWithDrawer;
    for (const PartTouch& touch : touches) {
        CHECK(touch.hold == Hold::Holds && touch.nearSliding < 0.05);
        if (!handleMovesItsCentre) CHECK_VEC(touch.at, Vec3({0.1, 0.05, 0}), 0.0015);
    }
}

void testWeightOfOneThing() {
    test("touches: a thing of any shape that rests is pushed up by just its weight, on Earth and on the Moon, under its middle");
    const std::pair<PartShape, Vec3> shapes[] = {
        {PartShape::Box, {0.05, 0.03, 0.04}},      {PartShape::Ball, cube(0.04)},
        {PartShape::Cylinder, {0.04, 0.04, 0.06}}, {PartShape::Cup, {0.06, 0.06, 0.07}},
        {PartShape::Bin, {0.12, 0.1, 0.05}},       {PartShape::CabinetWithDrawer, {0.12, 0.12, 0.10}}};
    for (const double gravity : {kEarth.metresPerSecond2, 1.6}) {
        for (const auto& [shape, size] : shapes) {
            for (const PartMaterial& material : {kPlastic, kMetal}) {
                checkPushedUpByItsWeight({0, {partOf(1, shape, size, {0.1, 0.05, 0.001}, material)}, gravity});
            }
        }
    }
}

void testTower() {
    test("touches: in a tower each thing is pressed by all that is on it, and each presses the one below it");
    SceneLayout tower{0, {}, kGravity};
    const PartMaterial materials[] = {kMetal, kWood, kPlastic, kRubber};
    double weights[4];
    for (int i = 0; i < 4; ++i) {
        tower.parts.push_back(partOf(i + 1, PartShape::Box, {0.05, 0.05, 0.03}, {0, 0, 0.0301 * i}, materials[i]));
        weights[i] = massKg(tower.parts.back()) * kGravity;
    }
    ScenePhysics physics;
    physics.play(tower);
    letTimePass(physics, 3);
    const std::vector<PartTouch> touches = physics.touchesSeenFrom(kFromAbove);
    for (const PartTouch& touch : touches) {
        CHECK_MSG(touch.pressed == touch.presser - 1 && touch.pushNewtons.z < 0, words(touches));
    }
    double weightAbove = 0;
    for (int i = 3; i >= 0; --i) {
        const double pushedDown = weightAbove, pushedUp = weights[i] + weightAbove;
        CHECK_NEAR(totalPressingNewtons(i + 1, touches) / (pushedUp + pushedDown), 1, 0.01);
        weightAbove += weights[i];
    }
}

void addFourWallsThatHoldHeap(SceneLayout& layout) {
    const Vec3 kAcrossX{0.01, 0.23, 0.12}, kAcrossY{0.23, 0.01, 0.12};
    layout.parts.push_back(anchored(partOf(1001, PartShape::Box, kAcrossX, {0.11, 0, 0.1})));
    layout.parts.push_back(anchored(partOf(1002, PartShape::Box, kAcrossX, {-0.11, 0, 0.1})));
    layout.parts.push_back(anchored(partOf(1003, PartShape::Box, kAcrossY, {0, 0.11, 0.1})));
    layout.parts.push_back(anchored(partOf(1004, PartShape::Box, kAcrossY, {0, -0.11, 0.1})));
}

SceneLayout heapOf(int count) {
    SceneLayout layout{0, {anchored(partOf(1000, PartShape::Table, {0.6, 0.6, 0.1}, {}, kOak))}, kGravity};
    addFourWallsThatHoldHeap(layout);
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
    int outOfBalance = 0, sliding = 0;
    double worst = 0;
    for (int id = 1; id <= 40; ++id) {
        const double weight = massKg(*layout.find(id)) * kGravity;
        const double unbalancedNewtons = length(netForceOn(id, touches) - Vec3{0, 0, weight});
        const double unbalancedShare = unbalancedNewtons / std::max(totalPressingNewtons(id, touches), weight);
        worst = std::max(worst, unbalancedShare);
        outOfBalance += unbalancedShare > 0.01;
    }
    for (const PartTouch& touch : touches) sliding += touch.hold == Hold::Slides;
    CHECK_MSG(outOfBalance == 0, number(outOfBalance) + " are not in balance, by up to " + number(worst));
    CHECK_MSG(sliding == 0, number(sliding));
    letTimePass(physics, 5);
    CHECK(isSame(physics.touchesSeenFrom(kFromAbove), touches));
}

void testBlockOnSlopes() {
    test("touches: a block on a slope nears sliding as the slope's tangent over the friction, and slides from the angle where that is 1");
    const std::pair<PartMaterial, PartMaterial> pairs[] = {
        {kPlastic, kPlastic}, {kWood, kMetal}, {kRubber, kWood}, {kPlastic, kIce}};
    for (const auto& [plate, block] : pairs) {
        const double friction = std::sqrt(plate.friction * block.friction);
        const double slidesAt = std::atan(friction) / kRadiansPerDegree;
        for (const double degreesPastSliding : {-0.9 * slidesAt, -0.5 * slidesAt, -0.5, 0.5, 5.0}) {
            const double degrees = slidesAt + degreesPastSliding, angle = degrees * kRadiansPerDegree;
            const BlockOnSlope slope = blockOnSlopeOf(degrees, plate, block);
            const SceneLayout layout{0, {slope.plate, slope.block}, kGravity};
            ScenePhysics physics;
            physics.play(layout);
            letTimePass(physics, 0.4);
            const std::vector<PartTouch> touches = physics.touchesSeenFrom(kFromAbove);
            const std::string which = std::string(block.name) + " on " + plate.name + " at " + number(degrees) +
                                      " degrees: " + words(touches);
            CHECK_MSG(touches.size() == 1, which);
            if (touches.size() != 1) continue;
            const double pressNewtonsByFormula = massKg(slope.block) * kGravity * std::cos(angle);
            const double nearSlidingByFormula = std::min(std::tan(angle) / friction, 1.0);
            CHECK_MSG(std::fabs(touches[0].pressNewtons / pressNewtonsByFormula - 1) < 0.01, which);
            CHECK_MSG(std::fabs(touches[0].nearSliding - nearSlidingByFormula) < 0.01, which);
            CHECK_MSG((touches[0].hold == Hold::Slides) == (degreesPastSliding > 0), which);
            CHECK_MSG(pressersOf(kBlockOnSlopeId, touches).front().hold == touches[0].hold, which);
        }
    }
}

std::vector<PartTouch> touchesOfSpinningBlock(const PartMaterial& material) {
    physics::World world({{0, 0, -kGravity}});
    world.add(physics::bodyOf(physics::floorBelow(), {}, physicsOf(material), physics::Motion::Still));
    physics::BodyPlan plan =
        physics::bodyOf(physics::box({0.05, 0.05, 0.03}), {{0, 0, 0.015}, {}}, physicsOf(material));
    plan.spin = {0, 0, 40};
    world.add(plan);
    for (int step = 0; step < 24; ++step) world.step();
    return touchesOf(world, {{}, {1, BodyOwner::Kind::Loose}}, {world, kFromAbove});
}

void testSpinningAndRolling() {
    test("touches: a block that spins where it stands slides, and a ball that rolls does not");
    const std::vector<PartTouch> spins = touchesOfSpinningBlock(kPlastic);
    CHECK_MSG(spins.size() == 1 && spins[0].hold == Hold::Slides && spins[0].nearSliding > 0.95, words(spins));
    const Vec3 friction = spins[0].pushNewtons + Vec3{0, 0, spins[0].pressNewtons};
    CHECK_MSG(length(friction) < 0.02 * spins[0].pressNewtons, words(spins[0].pushNewtons));
    BlockOnSlope slope = blockOnSlopeOf(8, kPlastic, kPlastic);
    Part& ball = slope.block;
    ball.shape = PartShape::Ball;
    ball.sizeMetres = cube(0.03);
    ScenePhysics physics;
    physics.play({0, {slope.plate, ball}, kGravity});
    letTimePass(physics, 0.6);
    const std::vector<PartTouch> rolls = physics.touchesSeenFrom(kFromAbove);
    CHECK_MSG(rolls.size() == 1 && rolls[0].hold == Hold::Holds, words(rolls));
    CHECK(length(positionOf(physics.moved().at(kBlockOnSlopeId)) - positionOf(worldFromPart(ball, 0))) > 0.05);
}

struct RaisedBlock {
    static constexpr int kBlockId = 10;
    SceneLayout layout = startScene().layout;
    ScenePhysics physics;

    RaisedBlock(double side, const PartMaterial& material) {
        const Pose kLowFingersDown{0, 3.5, 20, 73.2, 0, 0.35}, kHighFingersDown{0, -11.5, 20, 88.2, 0, 0.35};
        const std::vector<double> low = startScene().joints(kLowFingersDown),
                                  high = startScene().joints(kHighFingersDown);
        layout.parts[0].isAnchored = true;
        putOnThinPostBetweenFingers(side, material, low);
        physics.leadArm({low, false});
        physics.play(layout);
        closeFingersAndRaise(low, high);
    }
    const Part& block() const { return *layout.find(kBlockId); }

private:
    void putOnThinPostBetweenFingers(double side, const PartMaterial& material, const std::vector<double>& joints) {
        const Arm& arm = startScene().arm;
        const Mat4 gripper =
            worldFromPart(layout.parts[0], layout.floorZ) * forwardKinematics(arm.robot, joints)[arm.gripperLink];
        const Vec3 kInnerSideOfFixedFingertip{-0.0085, 0, -0.092};
        const Vec3 middle = transformPoint(gripper, kInnerSideOfFixedFingertip + Vec3{side / 2 + 0.001, 0, 0});
        const double blockUp = middle.z - side / 2 - layout.floorZ;
        Part block = partOf(kBlockId, PartShape::Box, cube(side), {middle.x, middle.y, blockUp}, material);
        const Vec3 acrossFingers = transformPoint(gripper, {1, 0, 0}) - transformPoint(gripper, {});
        block.turnDegrees.z = std::atan2(acrossFingers.y, acrossFingers.x) / kRadiansPerDegree;
        const Vec3 kPostMetres{0.01, 0.01, block.upMetres - kNewTableMetres.z};
        layout.parts.push_back(block);
        layout.parts.push_back(
            anchored(partOf(kBlockId + 1, PartShape::Box, kPostMetres, {middle.x, middle.y, kNewTableMetres.z})));
    }

    void closeFingersAndRaise(const std::vector<double>& low, const std::vector<double>& high) {
        const Arm& arm = startScene().arm;
        const int jaw = arm.jointMaps[kGripper].modelJoint;
        std::vector<double> joints = low;
        for (int picture = 0; picture < 240; ++picture) {
            const double raised = std::clamp((picture - 90) / 60.0, 0.0, 1.0), shut = std::min(picture / 40.0, 1.0);
            for (size_t k = 0; k < joints.size(); ++k) joints[k] = low[k] + (high[k] - low[k]) * raised;
            joints[jaw] = low[jaw] + (arm.robot.joints[jaw].lower - low[jaw]) * shut;
            physics.leadArm({joints, false});
            physics.letTimePass(kPictureSeconds);
        }
    }
};

void checkGrip(double side, const PartMaterial& material) {
    const RaisedBlock raised(side, material);
    const Part& block = raised.block();
    const std::string which = number(side) + " m of " + material.name + ": ";
    const Vec3 held = positionOf(raised.physics.moved().at(RaisedBlock::kBlockId));
    const Vec3 stood = positionOf(worldFromPart(block, raised.layout.floorZ));
    CHECK_MSG(held.z > stood.z + 0.01, which + words(stood) + " to " + words(held));
    const std::vector<PartTouch> touches = raised.physics.touchesSeenFrom(kFromAbove);
    const std::vector<PartTouch> fingers = touchesInvolving(RaisedBlock::kBlockId, touches);
    CHECK_MSG(fingers.size() == 2, which + words(fingers));
    if (fingers.size() != 2) return;

    const double weight = massKg(block) * kGravity;
    const PartTouch &one = fingers[0], &other = fingers[1];
    CHECK_MSG(std::fabs(length(one.pushNewtons) / length(other.pushNewtons) - 1) < 0.01, which + words(fingers));
    const bool leansOnEdgeOfFinger = side != 0.03;
    const double kAlikeWhenFlat = 0.01, kAlikeWhenLeaning = 0.1;
    CHECK_MSG(std::fabs(one.pressNewtons / other.pressNewtons - 1) <
                  (leansOnEdgeOfFinger ? kAlikeWhenLeaning : kAlikeWhenFlat),
              which + words(fingers));
    CHECK_MSG(one.pressNewtons > 5 * weight, which + words(fingers));
    const Vec3 force = netForceOn(RaisedBlock::kBlockId, touches);
    CHECK_MSG(length(force - Vec3{0, 0, weight}) < 0.01 * weight, which + number(weight) + " N, " + words(force));
    const Vec3 middle = (one.at + other.at) * 0.5;
    CHECK_MSG(length(one.at - other.at) > 0.8 * side && length(middle - held) < 0.5 * side, which + words(fingers));
    for (const PartTouch& touch : fingers) {
        CHECK_MSG(touch.pressed == RaisedBlock::kBlockId && dot(touch.pushNewtons, middle - touch.at) > 0,
                  which + "each finger presses inwards " + words(fingers));
    }
    const std::vector<Presser> pressers = pressersOf(RaisedBlock::kBlockId, touches);
    CHECK(pressers.size() == 1 && pressers[0].partId == raised.layout.parts[0].id && pressers[0].hold != Hold::Slides);
}

void testGrip() {
    test("touches: both fingers press alike on a block that the gripper holds, and what they do together carries its weight");
    for (const double side : {0.02, 0.03}) {
        for (const PartMaterial& material : {kWood, kRubber}) checkGrip(side, material);
    }
}

void testSlippingOut() {
    test("touches: a grip nears slipping as the weight of what it holds over what friction at both fingers could bear, and slips where that is 1");
    const double side = 0.03, slippery = 0.02;
    const double friction = std::sqrt(slippery * kPlastic.friction);
    const double kMostExtraFromFingersNotParallel = 0.1;
    int held = 0, slipped = 0;
    double hardestPressingNewtons = 0;
    for (const double grams : {20.0, 60.0, 120.0, 180.0, 240.0, 330.0, 450.0}) {
        const PartMaterial material{"slippery", grams / 1000 / (side * side * side), slippery, 0.1, 0.01};
        const RaisedBlock raised(side, material);
        const std::vector<PartTouch> touches = raised.physics.touchesSeenFrom(kFromAbove);
        double pressingNewtons = 0, nearSliding = 0;
        for (const PartTouch& touch : touches) {
            if (touch.presser == 1 && touch.pressed == RaisedBlock::kBlockId) {
                pressingNewtons += touch.pressNewtons;
                nearSliding = touch.nearSliding;
            }
        }
        const std::string which = number(grams) + " g: " + words(touches);
        const double weight = grams / 1000 * kGravity;
        if (pressingNewtons == 0) {
            ++slipped;
            CHECK_MSG(weight / (friction * hardestPressingNewtons) > 0.99, which + number(hardestPressingNewtons));
            continue;
        }
        ++held;
        hardestPressingNewtons = std::max(hardestPressingNewtons, pressingNewtons);
        const double shareOfFriction = weight / (friction * pressingNewtons);
        CHECK_MSG(nearSliding > shareOfFriction - 0.005 &&
                      nearSliding < shareOfFriction + kMostExtraFromFingersNotParallel,
                  which + number(shareOfFriction));
    }
    CHECK_MSG(held == 5 && slipped == 2, number(held) + " held, " + number(slipped) + " slipped");
}

struct LooseArm {
    const Robot& robot = startScene().arm.robot;
    const SceneLayout layout = onSmallSlab(startScene().layout);
    const int id = layout.parts[0].id;
    const Mat4 placed = worldFromPart(layout.parts[0], layout.floorZ);
    double kilograms = 0, weight = 0;

    LooseArm() {
        for (const Link& link : robot.links) kilograms += link.mass.kg;
        weight = kilograms * kGravity;
    }
    Vec3 centreOfMass(const std::vector<double>& joints) const {
        const std::vector<Mat4> links = forwardKinematics(robot, joints);
        Vec3 sum;
        for (size_t i = 0; i < links.size(); ++i) {
            const auto& mass = robot.links[i].mass;
            sum = sum + transformPoint(placed * links[i], mass.centre) * mass.kg;
        }
        return sum * (1 / kilograms);
    }
    Vec3 centreOfPressure(const std::vector<PartTouch>& touches) const {
        Vec3 sum;
        double newtons = 0;
        for (const PartTouch& touch : touches) {
            const bool touchesItself = touch.presser == touch.pressed;
            if (!involves(id, touch) || touchesItself) continue;
            sum = sum + touch.at * touch.pressNewtons;
            newtons += touch.pressNewtons;
        }
        return sum * (1 / newtons);
    }
    double frontEdgeOfBase() const {
        double edge = -1e9;
        for (const Vec3& corner : layout.parts[0].robot->baseOutline) {
            edge = std::max(edge, transformPoint(placed, corner).x);
        }
        return edge;
    }
    bool isBalanced(const std::vector<PartTouch>& touches) const {
        return length(netForceOn(id, touches) - Vec3{0, 0, weight}) < 0.01 * weight;
    }
};

void testLooseArm() {
    test("touches: what pushes a loose arm up is its weight and is right under its middle, at the edge of its base when it tips over, and its weight "
         "again once it lies");
    const LooseArm arm;
    const std::vector<double> folded = modelJointsFor(startScene().arm, kFoldedPose);
    const std::vector<double> reaching = startScene().joints({0, -10, -75, -5, 0, 0.3});
    const std::vector<double> stretched = startScene().joints({0, 75, -60, 0, 0, 0.3});
    ScenePhysics physics;
    physics.leadArm({folded, false});
    physics.play(arm.layout);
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
        CHECK_MSG(arm.isBalanced(standing), number(arm.weight) + " N: " + words(standing));
        const std::vector<double> saggedJoints = *physics.armJoints();
        const Vec3 pressure = arm.centreOfPressure(standing), mass = arm.centreOfMass(saggedJoints);
        CHECK_MSG(std::hypot(pressure.x - mass.x, pressure.y - mass.y) < 0.001,
                  words(pressure) + " and " + words(mass));
    }

    double farthestPressure = -1e9;
    leadTo(stretched, 240, [&] {
        const std::vector<PartTouch> touches = physics.touchesSeenFrom(kFromAbove);
        if (!touches.empty()) farthestPressure = std::max(farthestPressure, arm.centreOfPressure(touches).x);
        const double kBaseHasLeftTableDegrees = 3;
        return physics.moved().at(arm.id).at(2, 2) < std::cos(kBaseHasLeftTableDegrees * kRadiansPerDegree);
    });
    CHECK_MSG(std::fabs(farthestPressure - arm.frontEdgeOfBase()) < 0.004,
              words(Vec3{farthestPressure, arm.frontEdgeOfBase(), 0}));
    letTimePass(physics, 6);
    CHECK(physics.tippedOver() == std::vector<int>{arm.id});
    const std::vector<PartTouch> lying = physics.touchesSeenFrom(kFromAbove);
    CHECK_MSG(arm.isBalanced(lying), number(arm.weight) + " N: " + words(lying));
}

void testPlayingAndResetting() {
    test("touches: they stay through Pause, go on with Step, and are gone after Reset");
    const int kFloorId = 0, kBoxId = 3;
    const BlockOnSlope slope = blockOnSlopeOf(35, kPlastic, kPlastic);
    SceneLayout layout{
        0, {slope.plate, slope.block, partOf(kBoxId, PartShape::Box, cube(0.04), {0.6, 0, 0})}, kGravity};
    ScenePhysics physics;
    CHECK(physics.touchesSeenFrom(kFromAbove).empty());
    physics.play(layout);
    letTimePass(physics, 0.3);
    const std::vector<PartTouch> played = physics.touchesSeenFrom(kFromAbove);
    CHECK_MSG(played.size() == 2, words(played));
    physics.pause();
    physics.letTimePass(1);
    CHECK(isSame(physics.touchesSeenFrom(kFromAbove), played));
    const auto touchXOfBlock = [&](const std::vector<PartTouch>& touches) {
        const std::vector<PartTouch> ofBlock = touchesInvolving(kBlockOnSlopeId, touches);
        return ofBlock.empty() ? 0.0 : ofBlock.front().at.x;
    };
    const double blockXBefore = positionOf(physics.moved().at(kBlockOnSlopeId)).x;
    physics.step(layout);
    const std::vector<PartTouch> stepped = physics.touchesSeenFrom(kFromAbove);
    CHECK_MSG(stepped.size() == 2, words(stepped));
    const double blockXAfter = positionOf(physics.moved().at(kBlockOnSlopeId)).x;
    CHECK_NEAR(touchXOfBlock(stepped) - touchXOfBlock(played), blockXAfter - blockXBefore, 0.001);
    CHECK(touchXOfBlock(stepped) > touchXOfBlock(played) + 0.005);
    physics.reset();
    CHECK(physics.touchesSeenFrom(kFromAbove).empty());

    test("touches: after a part is deleted those of the others are still told by the right ones");
    layout.parts.erase(layout.parts.begin() + 1);
    physics.play(layout);
    letTimePass(physics, 0.5);
    const std::vector<PartTouch> left = physics.touchesSeenFrom(kFromAbove);
    CHECK_MSG(left.size() == 1 && involves(kBoxId, left[0]) && involves(kFloorId, left[0]), words(left));
    CHECK(pressersOf(kBlockOnSlopeId, left).empty() && pressersOf(kSlopeId, left).empty());
}

void testBesideRealArm() {
    test("touches: beside the real arm those of the one on screen are gone while physics is paused, as it goes on");
    const int kBoxId = 10;
    SceneLayout layout = startScene().layout;
    layout.parts.push_back(partOf(kBoxId, PartShape::Box, cube(0.04), {0.3, 0.3, kNewTableMetres.z}));
    ScenePhysics physics;
    physics.leadArm({modelJointsFor(startScene().arm, kFoldedPose), true});
    physics.play(layout);
    letTimePass(physics, 0.5);
    physics.pause();
    const std::vector<PartTouch> paused = physics.touchesSeenFrom(kFromAbove);
    CHECK_MSG(touchesInvolving(layout.parts[0].id, paused).empty(), words(paused));
    CHECK_MSG(touchesInvolving(kBoxId, paused).size() == 1, words(paused));
}

void testOnlyReads() {
    test("touches: all moves the same to the last bit, whether they are asked for in each picture or never");
    SceneLayout layout = heapOf(24);
    Part robot = startScene().layout.parts[0];
    robot.id = 2000;
    robot.upMetres = 0;
    robot.xMetres = -0.8;
    layout.parts.push_back(robot);
    const std::vector<double> folded = modelJointsFor(startScene().arm, kFoldedPose),
                              ahead = startScene().joints({0, 40, 0, 20, 0, 0.3});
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
    for (const auto& [id, place] : looked.moved()) {
        CHECK(std::memcmp(place.m, alone.moved().at(id).m, sizeof place.m) == 0);
    }
}

bool isInside(const Part& part, Vec3 at) {
    const Vec3 own = transformPoint(inverse(worldFromPart(part, 0)), at), half = part.sizeMetres * 0.5;
    if (part.shape == PartShape::Ball) return length(own) < half.x;
    if (std::fabs(own.z) > half.z) return false;
    if (part.shape == PartShape::Cylinder) return std::hypot(own.x, own.y) < half.x;
    return std::fabs(own.x) < half.x && std::fabs(own.y) < half.y;
}

Part randomScreenBetween(Vec3 eye, PartShape shape, Random& random) {
    const Vec3 midway{eye.x / 2 + random.between(-0.15, 0.15), eye.y / 2, eye.z / 2 - 0.1 + random.between(-0.1, 0.1)};
    const double side = random.between(0.05, 0.2);
    Part screen = anchored(partOf(2, shape, cube(side), {midway.x, midway.y, std::max(midway.z, 0.01)}));
    if (shape == PartShape::Box) {
        screen.sizeMetres = {random.between(0.02, 0.3), random.between(0.02, 0.2), random.between(0.02, 0.3)};
    }
    if (shape == PartShape::Cylinder) screen.sizeMetres.z = random.between(0.02, 0.3);
    screen.turnDegrees = {random.between(-180, 180), random.between(-180, 180), random.between(-180, 180)};
    return screen;
}

int pointsInside(const Part& part, Vec3 from, Vec3 to) {
    const int kPointsOnLine = 4000;
    int inside = 0;
    for (int i = 0; i < kPointsOnLine; ++i) {
        inside += isInside(part, from + (to - from) * (static_cast<double>(i) / kPointsOnLine));
    }
    return inside;
}

void testSight() {
    test("touches: one is behind something if a third thing is on the line to it from the eye, whatever its shape");
    Random random(11);
    int behind = 0, wrong = 0, tried = 0;
    const PartShape shapes[] = {PartShape::Box, PartShape::Ball, PartShape::Cylinder};
    for (int time = 0; time < 300; ++time) {
        const Part block = partOf(1, PartShape::Box, cube(0.04), {0, 0, 0}, kRubber);
        const Vec3 eye{random.between(-0.4, 0.4), -1, random.between(0.3, 0.8)};
        const Part screen = randomScreenBetween(eye, shapes[time % 3], random);
        ScenePhysics physics;
        physics.play({0, {block, screen}, kGravity});
        letTimePass(physics, 0.05);
        const std::vector<PartTouch> touches = physics.touchesSeenFrom(eye);
        CHECK_MSG(touches.size() == 1, words(touches));
        if (touches.size() != 1) continue;
        const int inside = pointsInside(screen, eye, touches[0].at);
        const bool isBehind = inside > 0, onlyGrazes = isBehind && inside < 8;
        if (onlyGrazes) continue;
        ++tried;
        behind += isBehind;
        wrong += touches[0].isBehind != isBehind;
    }
    CHECK_MSG(wrong == 0, number(wrong) + " of " + number(tried));
    CHECK_MSG(behind > 50 && tried - behind > 50, number(behind) + " of " + number(tried));
}

}

void testPartTouches() {
    testWeightOfOneThing();
    testTower();
    testHeap();
    testBlockOnSlopes();
    testSpinningAndRolling();
    testGrip();
    testSlippingOut();
    testLooseArm();
    testPlayingAndResetting();
    testBesideRealArm();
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
    std::printf(
        "Touches of a heap of 90 parts, up to %zu: middle %.3f ms, slowest of a hundred %.3f ms, "
        "slowest %.3f ms a picture.\n",
        most, milliseconds[milliseconds.size() / 2], milliseconds[milliseconds.size() * 99 / 100], milliseconds.back());
}
