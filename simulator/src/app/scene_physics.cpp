#include "scene_physics.h"

#include <algorithm>
#include <tuple>
#include <utility>

#include "openable_part.h"
#include "physics/hollow.h"
#include "ready_mesh.h"
#include "robot_model.h"

namespace {

Vec3 stretchedBy(Vec3 stretch, Vec3 at) { return {at.x * stretch.x, at.y * stretch.y, at.z * stretch.z}; }

// Copies of a part share the shapes of their pieces, as it takes a moment to make them.
class StlShapes {
public:
    struct Placed {
        physics::ShapePtr shape;
        Vec3 middle;  // In the part's axes.
    };

    const std::vector<Placed>& of(const Part& part) {
        const Vec3 size = part.sizeMetres, stretch = stretchOf(part);
        std::vector<Placed>& shapes = known_[{part.stl.get(), size.x, size.y, size.z}];
        if (!shapes.empty()) return shapes;
        for (const physics::Hull& hull : part.stl->pieces.get().hulls) {
            shapes.push_back({physics::shapeOf(hull, stretch), stretchedBy(stretch, hull.middle)});
        }
        return shapes;
    }

private:
    std::map<std::tuple<const ReadyMesh*, double, double, double>, std::vector<Placed>> known_;
};

// It touches with the convex pieces of its mesh, and weighs, tips and turns as the mesh itself.
physics::BodyPlan bodyOfStl(const Part& part, const physics::Pose& pose, StlShapes& shapes) {
    physics::BodyPlan plan;
    for (const StlShapes::Placed& piece : shapes.of(part)) plan.pieces.push_back({piece.shape, {piece.middle, {}}, physicsOf(part)});
    plan.mass = physics::ofDensity(part.densityKgPerM3, physics::stretched(part.stl->body.get().massPerDensity, stretchOf(part)));
    plan.pose = pose;
    return plan;
}

// Its legs and the sides of its frame touch too.
physics::BodyPlan bodyOfTable(const Part& part) {
    const TableForm form = tableFormOf(part.sizeMetres);
    physics::BodyPlan plan;
    const auto add = [&](physics::ShapePtr shape, Vec3 middle) { plan.pieces.push_back({std::move(shape), {middle, {}}, physicsOf(part)}); };
    add(physics::table(form.top.size, kTableCornerRadiusMetres), form.top.middle);
    for (const TableForm::Block& block : form.stand) add(physics::box(block.size), block.middle);
    return plan;
}

// Of all but a robot and what opens, which are several.
physics::BodyPlan bodyOf(const Part& part, double floorZ, StlShapes& stlShapes) {
    const physics::Pose pose = physics::poseOf(worldFromPart(part, floorZ));
    const auto placed = [&](physics::BodyPlan plan) {
        plan.pose = pose;
        return plan;
    };
    const auto ofShape = [&](physics::ShapePtr shape) {
        return physics::bodyOf(std::move(shape), pose, physicsOf(part));
    };
    switch (part.shape) {
        case PartShape::Box:
            return ofShape(physics::box(part.sizeMetres));
        case PartShape::Ball:
            return ofShape(physics::ball(part.sizeMetres));
        case PartShape::Cylinder:
            return ofShape(physics::cylinder(part.sizeMetres));
        case PartShape::Cup:
            return placed(physics::cup(part.sizeMetres, wallMetres(part), physicsOf(part)));
        case PartShape::Bin:
            return placed(physics::bin(part.sizeMetres, wallMetres(part), physicsOf(part)));
        case PartShape::Table:
            return placed(bodyOfTable(part));
        case PartShape::Stl:
            return bodyOfStl(part, pose, stlShapes);
        case PartShape::BoxWithLid:
        case PartShape::CabinetWithDoor:
        case PartShape::CabinetWithDrawer:
        case PartShape::Robot:
            return {};
    }
}

physics::Motion motionOf(const Part& part) {
    return part.isAnchored ? physics::Motion::Still : physics::Motion::Free;
}

void addRobot(const Part& part, double floorZ, const std::vector<double>& joints, SceneBodies& bodies) {
    const RobotModel& model = *part.robot;
    const physics::Pose placed = physics::poseOf(worldFromPart(part, floorZ));
    const ArmInWorld arm =
        addArm(bodies.world, *model.robot, model.armPieces.get(), placed, joints, kArmMotors, motionOf(part));
    if (!part.isAnchored) bodies.bodyOfPart[part.id] = arm.base;
    const std::optional<ArmLead> holds = part.followsArm ? std::nullopt : std::optional<ArmLead>({joints, false});
    bodies.robots.insert({part.id, {LedArm(arm, placed, joints), holds}});
}

void addOpenable(const Part& part, double floorZ, SceneBodies& bodies) {
    const physics::OpenableForm form = formOf(part);
    const physics::Openable plan = physics::openable(form, physicsOf(part), part.opening.moves);
    const physics::Pose placed = physics::poseOf(worldFromPart(part, floorZ));
    const physics::OpenableInWorld added =
        physics::addOpenable(bodies.world, plan, placed, motionOf(part), part.opening.share * form.highest);
    if (!part.isAnchored) bodies.bodyOfPart[part.id] = added.frame;
    bodies.openables[part.id] = {added, form.highest};
}

}

SceneBodies bodiesOf(const SceneLayout& placed, const std::vector<double>& armJoints) {
    SceneBodies bodies{physics::World({{0, 0, -placed.gravityMetresPerSecond2}}), {}, {}, {}, {}};
    bodies.world.add(physics::bodyOf(physics::floorBelow(), {{0, 0, placed.floorZ}, {}}, physicsOf(kTableTop),
                                     physics::Motion::Still));
    using Kind = BodyOwner::Kind;
    const auto lastAreOf = [&](int partId, Kind kind) { bodies.ownerOfBody.resize(bodies.world.bodyCount(), {partId, kind}); };
    lastAreOf(0, Kind::Still);
    StlShapes stlShapes;
    for (const Part& part : placed.parts) {
        if (part.followsArm) continue;
        if (part.robot) {
            addRobot(part, placed.floorZ, part.joints, bodies);
            lastAreOf(part.id, Kind::Robot);
            continue;
        }
        if (isOpenable(part)) {
            addOpenable(part, placed.floorZ, bodies);
            lastAreOf(part.id, part.isAnchored ? Kind::Still : Kind::Loose);
            continue;
        }
        physics::BodyPlan plan = bodyOf(part, placed.floorZ, stlShapes);
        plan.motion = motionOf(part);
        const int body = bodies.world.add(plan);
        if (!part.isAnchored) bodies.bodyOfPart[part.id] = body;
        lastAreOf(part.id, part.isAnchored ? Kind::Still : Kind::Loose);
    }
    if (const Part* const arm = placed.arm(); arm && !armJoints.empty()) {
        addRobot(*arm, placed.floorZ, armJoints, bodies);
        lastAreOf(arm->id, Kind::Robot);
    }
    // The editor keeps them apart as they are placed, but then the arm follows a recording, and may do so into another one.
    for (const auto& [part, robot] : bodies.robots) robot.arm.letPassUntilApart(bodies.world);
    return bodies;
}

void ScenePhysics::prepare(const SceneLayout& placed) {
    pieceWork_.workOutAllOf(placed);
    if (!isWaiting() || partWithoutPieces(placed)) return;
    const bool plays = std::exchange(waitingFor_, WaitingFor::Nothing) == WaitingFor::Play;
    beginUnlessOn(placed);
    run_->isPlaying = plays;
    const double kPictureSeconds = 1.0 / 60;
    if (!plays) goOn(kPictureSeconds);
}

void ScenePhysics::play(const SceneLayout& placed) {
    waitingFor_ = WaitingFor::Play;
    prepare(placed);
}

void ScenePhysics::step(const SceneLayout& placed) {
    waitingFor_ = WaitingFor::Step;
    prepare(placed);
}

void ScenePhysics::pause() {
    if (run_) run_->isPlaying = false;
}

void ScenePhysics::reset() {
    waitingFor_ = WaitingFor::Nothing;
    jobs.end();
    grabs_.clear();
    run_.reset();
    moved_.clear();
    opened_.clear();
    robotJoints_.clear();
    tippedOver_.clear();
}

void ScenePhysics::letTimePass(double realSeconds) {
    const double kLongestPictureSeconds = 0.1;  // After a hitch things go on from where they are, and don't leap.
    const double seconds = std::min(realSeconds, kLongestPictureSeconds);
    if (isPlaying()) goOn(seconds * timeSpeed);
    if (!playsArmsOnly()) return;
    jobs.advance(seconds);
    robotJoints_ = jobs.jointsOfOthers();
}

void ScenePhysics::followClock(double now) {
    letTimePass(now - std::exchange(clock_, now));
}

void ScenePhysics::leadArm(ArmLead lead) {
    const bool isOtherLead = lead.isMeasured != armLead_.isMeasured;
    armLead_ = std::move(lead);
    if (run_ && isOtherLead) noteWhereAllIs();
}

ArmLead ScenePhysics::leadOf(int part, const SceneRobot& robot) const {
    if (std::optional<std::vector<double>> atWork = jobs.jointsOf(part)) return {std::move(*atWork), false};
    return robot.holds ? *robot.holds : armLead_;
}

const LedArm* ScenePhysics::follower() const {
    if (!run_) return nullptr;
    for (const auto& [part, robot] : run_->robots) {
        if (!robot.holds) return &robot.arm;
    }
    return nullptr;
}

std::optional<std::vector<double>> ScenePhysics::armJoints() const {
    if (!run_) return jobs.jointsOfFollower();
    if (!follower() || (armLead_.isMeasured && !run_->isPlaying)) return std::nullopt;
    return follower()->jointsShown(run_->playback);
}

std::vector<double> ScenePhysics::motorLoadsOf(int robot) const {
    if (!run_) return {};
    const auto found = run_->robots.find(robot);
    return found != run_->robots.end() ? found->second.arm.loads() : std::vector<double>{};
}

std::vector<PartTouch> ScenePhysics::touchesSeenFrom(Vec3 eye) const {
    if (!run_) return {};
    const physics::World& world = run_->playback.world();
    std::vector<PartTouch> touches = touchesOf(world, run_->ownerOfBody, {world, eye});
    if (run_->isPlaying || !armLead_.isMeasured) return touches;
    // Beside the real arm the one on screen goes on while physics is paused, and leaves what it touched.
    const auto isOfFollower = [&](int part) {
        const auto robot = run_->robots.find(part);
        return robot != run_->robots.end() && !robot->second.holds;
    };
    touches.erase(std::remove_if(touches.begin(), touches.end(), [&](const PartTouch& touch) {
        return isOfFollower(touch.presser) || isOfFollower(touch.pressed);
    }), touches.end());
    return touches;
}

std::optional<GrabScene> ScenePhysics::grabScene(int robot, int thing) const {
    if (!run_) return std::nullopt;
    const auto arm = run_->robots.find(robot);
    const auto body = run_->bodyOfPart.find(thing);
    if (arm == run_->robots.end() || body == run_->bodyOfPart.end()) return std::nullopt;
    return GrabScene{run_->playback.world(), arm->second.arm.inWorld(), body->second};
}

std::string ScenePhysics::grab(const Part& robot, int thing, const Arm& arm, Grab::SelfDepth selfDepth) {
    const std::optional<GrabScene> scene = grabScene(robot.id, thing);
    if (!scene) return "can't be moved.";
    if (jobs.isPlaying(robot.id)) return "has to wait: " + robot.name + " plays " + robot.job.recording + ".";
    const std::vector<double> joints = leadOf(robot.id, run_->robots.at(robot.id)).joints;
    Grabbing grabbing{Grab(arm, robot.robot->armPieces.get(), std::move(selfDepth)), thing};
    const std::string why = grabbing.grab.take(*scene, joints);
    if (!why.empty()) return why;
    grabs_.erase(robot.id);
    grabs_.emplace(robot.id, std::move(grabbing));
    jobs.leadFrom(robot, joints);
    return "";
}

std::string ScenePhysics::letGo(int robot) {
    const auto grabbing = grabs_.find(robot);
    if (grabbing == grabs_.end()) return "is not held.";
    const std::optional<GrabScene> scene = grabScene(robot, grabbing->second.thing);
    return scene ? grabbing->second.grab.letGo(*scene, leadOf(robot, run_->robots.at(robot)).joints) : "is not held.";
}

void ScenePhysics::stopGrabbing(int robot) {
    const auto grabbing = grabs_.find(robot);
    if (grabbing == grabs_.end()) return;
    if (const std::optional<GrabScene> scene = grabScene(robot, grabbing->second.thing)) grabbing->second.grab.stop(*scene);
}

const Grabbing* ScenePhysics::grabbingOf(int robot) const {
    const auto grabbing = grabs_.find(robot);
    return grabbing != grabs_.end() ? &grabbing->second : nullptr;
}

void ScenePhysics::stepGrabs() {
    for (auto each = grabs_.begin(); each != grabs_.end();) each = jobs.isLed(each->first) ? std::next(each) : grabs_.erase(each);
    for (auto& [robot, grabbing] : grabs_) {
        if (const std::optional<GrabScene> scene = grabScene(robot, grabbing.thing)) grabbing.grab.step(*scene);
        if (grabbing.grab.isMoving()) jobs.lead(robot, grabbing.grab.joints());
    }
}

void ScenePhysics::beginUnlessOn(const SceneLayout& placed) {
    if (run_) return;
    SceneLayout atWork = placed;
    for (const auto& [part, joints] : jobs.jointsOfOthers()) atWork.find(part)->joints = joints;
    SceneBodies bodies = bodiesOf(atWork, jobs.jointsOfFollower().value_or(armLead_.joints));
    run_ = Run{physics::Playback(std::move(bodies.world)), std::move(bodies.bodyOfPart), std::move(bodies.openables),
               std::move(bodies.robots), std::move(bodies.ownerOfBody)};
    noteWhereAllIs();
}

void ScenePhysics::goOn(double seconds) {
    run_->playback.advance(seconds, [this](physics::World& world) {
        jobs.advance(physics::World::kStepSeconds);
        stepGrabs();
        for (auto& [part, robot] : run_->robots) robot.arm.beforeStep(world, leadOf(part, robot));
    });
    run_->seconds += seconds;
    noteWhereAllIs();
    noteWhoTippedOver();
}

// What is at rest is where it is. Worked out as between two steps it would change by its last bits.
Mat4 ScenePhysics::placeOfBody(int body) const {
    const physics::World& world = run_->playback.world();
    return physics::matrixOf(world.isAsleep(body) ? world.pose(body) : run_->playback.shownPose(body));
}

void ScenePhysics::noteWhereAllIs() {
    moved_.clear();
    for (const auto& [part, robot] : run_->robots) {
        if (robot.holds) robotJoints_[part] = robot.arm.jointsShown(run_->playback);
    }
    for (const auto& [part, body] : run_->bodyOfPart) {
        const auto robot = run_->robots.find(part);
        const bool isHeld = robot != run_->robots.end() && !robot->second.holds && armLead_.isMeasured;
        if (isHeld) continue;  // Where it was placed, also while physics is paused and has not put it back yet.
        moved_[part] = placeOfBody(body);
    }
    for (const auto& [part, openable] : run_->openables) {
        const double angle = run_->playback.world().angle(openable.bodies.hinge);
        opened_[part] = {placeOfBody(openable.bodies.moving), angle / openable.highest};
    }
}

void ScenePhysics::noteWhoTippedOver() {
    // An arm that tips comes to lie on its side, or leans on its gripper by 15 degrees and more. One that is only rocked by its
    // own quick moves leans by a degree or two.
    const double kTippedRadians = 10 * kRadiansPerDegree;
    for (const auto& [part, robot] : run_->robots) {
        const bool isKnown = std::count(tippedOver_.begin(), tippedOver_.end(), part) > 0;
        if (!isKnown && robot.arm.leaning(run_->playback.world()) > kTippedRadians) tippedOver_.push_back(part);
    }
}
