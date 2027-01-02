#include "scene_physics.h"

#include <algorithm>
#include <cmath>
#include <tuple>
#include <utility>

#include "control_part.h"
#include "openable_part.h"
#include "pad_and_pencil.h"
#include "physics/control.h"
#include "physics/hollow.h"
#include "physics/openable.h"
#include "ready_mesh.h"
#include "robot_model.h"

namespace {

bool isSameAngle(double a, double b) {
    const double kSameRadians = 1e-4;
    return std::fabs(a - b) < kSameRadians;
}

bool areSameAngles(const std::vector<double>& a, const std::vector<double>& b) {
    return std::equal(a.begin(), a.end(), b.begin(), b.end(), isSameAngle);
}

void refuseToStandOnRobots(GrabPlace& place, const std::vector<BodyOwner>& owners) {
    const bool isOnRobot = place.why == GrabPlace::Why::Nothing && place.body >= 0 && owners[place.body].kind == BodyOwner::Kind::Robot;
    if (isOnRobot) place.why = GrabPlace::Why::OnTheArm;
}

Vec3 stretchedBy(Vec3 stretch, Vec3 at) { return {at.x * stretch.x, at.y * stretch.y, at.z * stretch.z}; }

class SharedStlShapes {
public:
    struct Placed {
        physics::ShapePtr shape;
        Vec3 middleInPart;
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

physics::BodyPlan bodyOfStl(const Part& part, const physics::Pose& pose, SharedStlShapes& shapes) {
    physics::BodyPlan plan;
    for (const SharedStlShapes::Placed& piece : shapes.of(part)) plan.pieces.push_back({piece.shape, {piece.middleInPart, {}}, physicsOf(part)});
    plan.mass = physics::ofDensity(part.densityKgPerM3, physics::stretched(part.stl->body.get().massPerDensity, stretchOf(part)));
    plan.pose = pose;
    return plan;
}

physics::BodyPlan bodyOfTable(const Part& part) {
    const TableForm form = tableFormOf(part.sizeMetres);
    physics::BodyPlan plan;
    const auto add = [&](physics::ShapePtr shape, Vec3 middle) { plan.pieces.push_back({std::move(shape), {middle, {}}, physicsOf(part)}); };
    add(physics::table(form.top.size, kTableCornerRadiusMetres), form.top.middle);
    for (const TableForm::Block& block : form.stand) add(physics::box(block.size), block.middle);
    return plan;
}

physics::BodyPlan bodyOfSinglePiece(const Part& part, double floorZ, SharedStlShapes& stlShapes) {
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
        case PartShape::Pad:
            return ofShape(physics::box(part.sizeMetres));
        case PartShape::Pencil:
            return placed(bodyOfPencil(physicsOf(part)));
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
        case PartShape::Button:
        case PartShape::Switch:
        case PartShape::Knob:
        case PartShape::Robot:
            return {};
    }
}

const double kPictureSeconds = 1.0 / 60;
const double kLongestCatchUpSeconds = 0.1;
const long kLongestPictureSteps = 48;

Vec3 levelIfNearly(Vec3 turnDegrees) {
    const double kNearlyDegrees = 0.05;
    const bool isLevel = std::fabs(turnDegrees.x) < kNearlyDegrees && std::fabs(turnDegrees.y) < kNearlyDegrees;
    return isLevel ? Vec3{0, 0, turnDegrees.z} : turnDegrees;
}

enum class Standing { Exactly, LevelIfNearly };

Part standingAt(const Mat4& place, Part part, double floorZ, Standing standing) {
    const auto turn = [&](int row, int column) { return place.at(row, column); };
    part.turnDegrees = Vec3{std::atan2(turn(2, 1), turn(2, 2)), std::asin(std::clamp(-turn(2, 0), -1.0, 1.0)), std::atan2(turn(1, 0), turn(0, 0))} *
                       (1 / kRadiansPerDegree);
    if (standing == Standing::LevelIfNearly) part.turnDegrees = levelIfNearly(part.turnDegrees);
    const Mat4 nearly = worldFromPart(part, floorZ);
    part.xMetres += place.at(0, 3) - nearly.at(0, 3);
    part.yMetres += place.at(1, 3) - nearly.at(1, 3);
    part.upMetres += place.at(2, 3) - nearly.at(2, 3);
    return part;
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
    const std::optional<ArmLead> leadAsPlaced = part.followsArm ? std::nullopt : std::optional<ArmLead>({joints, false, part.jointsMadeBy});
    bodies.robots.insert({part.id, {LedArm(arm, placed, joints), leadAsPlaced}});
}

void addOpenable(const Part& part, double floorZ, SceneBodies& bodies) {
    const physics::OpenableForm form = formOf(part);
    const physics::Openable plan = physics::openable(form, physicsOf(part), part.opening.moves);
    const physics::Pose placed = physics::poseOf(worldFromPart(part, floorZ));
    const physics::OpenableInWorld added =
        physics::addOpenable(bodies.world, plan, placed, motionOf(part), part.opening.share * form.highest);
    if (!part.isAnchored) bodies.bodyOfPart[part.id] = added.frame;
    bodies.movingPieces[part.id] = {added.frame, added.moving, added.hinge, 0, form.highest};
}

void addControl(const Part& part, double floorZ, SceneBodies& bodies) {
    const physics::ControlForm form = controlFormOf(part);
    const physics::Control plan = physics::control(form, physicsOf(part), part.resistance);
    const physics::Pose placed = physics::poseOf(worldFromPart(part, floorZ));
    const physics::ControlInWorld added = physics::addControl(bodies.world, plan, placed, motionOf(part), part.opening.share);
    if (!part.isAnchored) bodies.bodyOfPart[part.id] = added.base;
    bodies.movingPieces[part.id] = {added.base, added.moving, added.hinge, form.lowest, form.highest};
}

}

Part standingAt(const physics::Pose& place, const Part& part, double floorZ) {
    return standingAt(physics::matrixOf(place), part, floorZ, Standing::LevelIfNearly);
}

std::vector<int> handleIn(const std::map<int, std::vector<int>>& handleOfBody, int body) {
    const auto handle = handleOfBody.find(body);
    return handle == handleOfBody.end() ? std::vector<int>{} : handle->second;
}

SceneBodies bodiesOf(const SceneLayout& placed, const std::vector<double>& armJoints) {
    SceneBodies bodies{physics::World({{0, 0, -placed.gravityMetresPerSecond2}}), {}, {}, {}, {}, {}, {}};
    bodies.world.add(physics::bodyOf(physics::floorBelow(), {{0, 0, placed.floorZ}, {}}, physicsOf(kTableTop),
                                     physics::Motion::Still));
    using Kind = BodyOwner::Kind;
    const auto lastAreOf = [&](int partId, Kind kind) { bodies.ownerOfBody.resize(bodies.world.bodyCount(), {partId, kind}); };
    lastAreOf(0, Kind::Still);
    SharedStlShapes stlShapes;
    for (const Part& part : placed.parts) {
        if (part.followsArm) continue;
        if (part.robot) {
            addRobot(part, placed.floorZ, part.joints, bodies);
            lastAreOf(part.id, Kind::Robot);
            continue;
        }
        if (isOpenable(part) || isControl(part)) {
            (isControl(part) ? addControl : addOpenable)(part, placed.floorZ, bodies);
            lastAreOf(part.id, part.isAnchored ? Kind::Still : Kind::Loose);
            continue;
        }
        physics::BodyPlan plan = bodyOfSinglePiece(part, placed.floorZ, stlShapes);
        plan.motion = motionOf(part);
        const int body = bodies.world.add(plan);
        const int firstPiece = bodies.world.pieceCount() - static_cast<int>(plan.pieces.size());
        if (part.shape == PartShape::Pad) bodies.pads.addPad(part.id, {body, firstPiece});
        if (part.shape == PartShape::Pencil) {
            bodies.pads.addPencil(part.id, {body, firstPiece});
            bodies.handleOfBody[body] = {firstPiece + kHolderOfPencil};
        }
        if (!part.isAnchored) bodies.bodyOfPart[part.id] = body;
        lastAreOf(part.id, part.isAnchored ? Kind::Still : Kind::Loose);
    }
    if (const Part* const arm = placed.arm(); arm && !armJoints.empty()) {
        addRobot(*arm, placed.floorZ, armJoints, bodies);
        lastAreOf(arm->id, Kind::Robot);
    }
    for (const auto& [part, robot] : bodies.robots) robot.arm.letPassUntilApart(bodies.world);
    return bodies;
}

void ScenePhysics::prepare(const SceneLayout& placed) {
    pieceWork_.startCuttingPiecesOf(placed);
    if (!isWaiting() || partWithoutPieces(placed)) return;
    const bool plays = std::exchange(waitingFor_, WaitingFor::Nothing) == WaitingFor::Play;
    beginUnlessOn(placed);
    run_->isPlaying = plays;
    if (!plays) goOn(kPictureSeconds);
}

void ScenePhysics::play(const SceneLayout& placed) {
    if (replay_) {
        if (replay_->seconds >= replay_->recorded->seconds()) goTo(0);
        replay_->isPlaying = true;
        return;
    }
    waitingFor_ = WaitingFor::Play;
    prepare(placed);
}

void ScenePhysics::step(const SceneLayout& placed) {
    if (replay_) return goTo(replay_->seconds + kPictureSeconds);
    waitingFor_ = WaitingFor::Step;
    prepare(placed);
}

void ScenePhysics::pause() {
    if (run_) run_->isPlaying = false;
    if (replay_) replay_->isPlaying = false;
    armsArePaused_ = playsArmsOnly();
}

void ScenePhysics::reset() {
    finishRecording();
    waitingFor_ = WaitingFor::Nothing;
    jobs.end();
    armsArePaused_ = false;
    grabs_.clear();
    heldAtStart_.clear();
    run_.reset();
    replay_.reset();
    again_.reset();
    moved_.clear();
    opened_.clear();
    robotJoints_.clear();
    tippedOver_.clear();
}

void ScenePhysics::letTimePass(double realSeconds) {
    const double seconds = std::min(realSeconds, kLongestCatchUpSeconds);
    if (replay_) {
        if (!replay_->isPlaying) return;
        goTo(replay_->seconds + seconds * timeSpeed);
        replay_->isPlaying = replay_->seconds < replay_->recorded->seconds();
        return;
    }
    const double passed = seconds * (isGoing() ? timeSpeed : 1);
    worldSeconds_ += passed;
    const bool isPaused = playsArmsOnly() && armsArePaused_;
    if (!run_ && !isPaused) secondsNotPaused_ += passed;
    if (!run_ && !isWaiting()) noteWhatIsLedWithoutPhysics();
    if (recorder_ && !run_ && !isWaiting()) recordWithoutPhysics(playsArmsOnly() ? seconds * timeSpeed : seconds);
    if (isPlaying()) goOn(seconds * timeSpeed);
    if (!playsArmsOnly()) return;
    if (!armsArePaused_) jobs.advance(seconds * timeSpeed);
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
    if (again_) {
        const std::optional<ArmLead> told = again_->recorded->leadAt(again_->recorded->indexOf(part), again_->step);
        return told ? *told : robot.leadAsPlaced ? *robot.leadAsPlaced : armLead_;
    }
    ArmLead lead = askedOf(part, robot);
    if (!lead.isMeasured) lead.stepsUntilNext = isLedEachStep(part) ? 1 : stepsOfPicture_;
    const auto held = heldAtStart_.find(part);
    if (lead.isMeasured || held == heldAtStart_.end() || jobs.isPlaying(part)) return lead;
    const auto& [joints, motorGoals, madeBy] = held->second;
    const bool isLedByAnother = isHandOrSliders(lead.madeBy) && !isHandOrSliders(madeBy) && !jobs.isMovedBySliders(part);
    if (isLedByAnother) return lead;
    for (size_t i = 0; i < lead.joints.size(); ++i) {
        if (isSameAngle(lead.joints[i], joints[i])) lead.joints[i] = motorGoals[i];
    }
    return lead;
}

ArmLead ScenePhysics::askedOf(int part, const SceneRobot& robot) const {
    if (std::optional<std::vector<double>> atWork = jobs.jointsOf(part)) return {std::move(*atWork), false, jobs.makerOf(part), std::nullopt, jobs.isAsRealArm(part)};
    return robot.leadAsPlaced ? *robot.leadAsPlaced : armLead_;
}

bool ScenePhysics::isLedEachStep(int part) const {
    const Grabbing* const grabbing = grabbingOf(part);
    const bool playsOrJustEnded = jobs.positionOf(part).has_value();
    return playsOrJustEnded || (grabbing && grabbing->grab.isMoving());
}

const LedArm* ScenePhysics::follower() const {
    if (!run_) return nullptr;
    for (const auto& [part, robot] : run_->robots) {
        if (!robot.leadAsPlaced) return &robot.arm;
    }
    return nullptr;
}

std::optional<std::vector<double>> ScenePhysics::armJoints() const {
    if (replay_) return replay_->followerJoints;
    if (!run_) return jobs.jointsOfFollower();
    if (!follower() || (armLead_.isMeasured && !run_->isPlaying)) return std::nullopt;
    return follower()->jointsShown(run_->playback);
}

std::optional<std::vector<double>> ScenePhysics::jointsLedTo(int robot) const {
    if (std::optional<std::vector<double>> atWork = jobs.jointsOf(robot)) return atWork;
    if (!run_ || again_) return std::nullopt;
    const auto found = run_->robots.find(robot);
    return found != run_->robots.end() ? std::optional(leadOf(robot, found->second).joints) : std::nullopt;
}

std::vector<double> ScenePhysics::motorGoalsOf(const Part& part) const {
    if (!run_ || !run_->robots.count(part.id)) return {};
    const ArmLead lead = leadOf(part.id, run_->robots.at(part.id));
    const bool isHeldElsewhere = !lead.isMeasured && lead.joints.size() == part.joints.size() && lead.joints != part.joints;
    return isHeldElsewhere ? lead.joints : std::vector<double>{};
}

SceneLayout ScenePhysics::asItIsNow(SceneLayout placed) const {
    for (Part& part : placed.parts) {
        const std::vector<double> jointsBefore = part.joints, goalsBefore = part.motorGoals;
        if (const auto place = moved_.find(part.id); place != moved_.end()) {
            part = standingAt(place->second, part, placed.floorZ, Standing::LevelIfNearly);
            part.xMetres = kPartXMetres.nearestTo(part.xMetres);
            part.yMetres = kPartYMetres.nearestTo(part.yMetres);
            part.upMetres = kPartUpMetres.nearestTo(part.upMetres);
        }
        if (const auto open = opened_.find(part.id); open != opened_.end()) part.opening.share = std::clamp(open->second.share, 0.0, 1.0);
        if (const auto joints = robotJoints_.find(part.id); joints != robotJoints_.end()) part.joints = joints->second;
        if (part.followsArm) part.joints = armJoints().value_or(part.joints);
        part.motorGoals = motorGoalsOf(part);
        const bool isOtherPose = part.joints != jointsBefore;
        if (isOtherPose) part.jointsMadeBy = makerOfPose(part);
        const bool needsMakerOfGoals = !part.motorGoals.empty() && (isOtherPose || part.motorGoals != goalsBefore);
        if (needsMakerOfGoals) part.jointsMadeBy = worseOf(part.jointsMadeBy, leadOf(part.id, run_->robots.at(part.id)).madeBy);
    }
    return placed;
}

std::vector<double> ScenePhysics::motorLoadsOf(int robot) const {
    if (!run_) return {};
    const auto found = run_->robots.find(robot);
    return found != run_->robots.end() ? found->second.arm.motorLoadShares() : std::vector<double>{};
}

std::vector<PartTouch> ScenePhysics::touchesSeenFrom(Vec3 eye) const {
    if (!run_) return {};
    const physics::World& world = run_->playback.world();
    std::vector<PartTouch> touches = touchesOf(world, run_->ownerOfBody, {world, eye});
    const bool followerMovesOnWhilePaused = !run_->isPlaying && armLead_.isMeasured;
    if (!followerMovesOnWhilePaused) return touches;
    const auto isOfFollower = [&](int part) {
        const auto robot = run_->robots.find(part);
        return robot != run_->robots.end() && !robot->second.leadAsPlaced;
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
    return GrabScene{run_->playback.world(), arm->second.arm.inWorld(), body->second, handleIn(run_->handleOfBody, body->second)};
}

std::string ScenePhysics::grab(const Part& robot, int thing, const Arm& arm, Grab::SelfDepth selfDepth) {
    const std::optional<GrabScene> scene = grabScene(robot.id, thing);
    if (!scene) return "can't be moved.";
    if (jobs.isPlaying(robot.id)) return "has to wait: " + robot.name + " plays " + robot.job.recording + ".";
    const ArmLead lead = leadOf(robot.id, run_->robots.at(robot.id));
    Grabbing grabbing{Grab(arm, robot.robot->armPieces.get(), std::move(selfDepth)), thing, robot.robot};
    const std::string why = grabbing.grab.take(*scene, lead.joints);
    if (!why.empty()) return why;
    grabs_.erase(robot.id);
    grabs_.emplace(robot.id, std::move(grabbing));
    jobs.holdFrom(robot, lead);
    return "";
}

std::string whyNotRightHere(const GrabPlace& place) {
    if (place.why == GrabPlace::Why::NothingCarriesIt) return "can't stay here: nothing below would carry it. Take it to a free spot.";
    if (place.why != GrabPlace::Why::Nothing) return "can't be put down here. Take it to where the gripper can point down.";
    return "";
}

std::string ScenePhysics::letGo(int robot) {
    const auto grabbing = grabs_.find(robot);
    if (grabbing == grabs_.end()) return "is not held.";
    const std::optional<GrabScene> scene = grabScene(robot, grabbing->second.thing);
    if (!scene) return "is not held.";
    const std::vector<double> joints = leadOf(robot, run_->robots.at(robot)).joints;
    GrabPlace place = grabbing->second.grab.lookRightBelow(*scene, joints);
    refuseToStandOnRobots(place, run_->ownerOfBody);
    if (const std::string why = whyNotRightHere(place); !why.empty()) return why;
    grabbing->second.grab.putAt(*scene, joints, place, Grab::Doing::TurningDown);
    return "";
}

std::optional<physics::Pose> ScenePhysics::thingInGripper(int robot) const {
    const Grabbing* const grabbing = grabbingOf(robot);
    const std::optional<GrabScene> scene = grabbing ? grabScene(robot, grabbing->thing) : std::nullopt;
    return scene ? std::optional<physics::Pose>(grabbing->grab.thingInGripper(*scene)) : std::nullopt;
}

std::optional<int> ScenePhysics::partOfBody(int body) const {
    if (!run_ || body < 0 || body >= static_cast<int>(run_->ownerOfBody.size())) return std::nullopt;
    return run_->ownerOfBody[body].partId;
}

std::optional<GrabPlace> ScenePhysics::lookAtPlace(int robot, const PlaceWish& wish, bool isQuick) const {
    const Grabbing* const grabbing = grabbingOf(robot);
    const std::optional<GrabScene> scene = grabbing ? grabScene(robot, grabbing->thing) : std::nullopt;
    if (!scene) return std::nullopt;
    GrabPlace place = grabbing->grab.lookAtPlace(*scene, leadOf(robot, run_->robots.at(robot)).joints, wish, isQuick);
    refuseToStandOnRobots(place, run_->ownerOfBody);
    return place;
}

std::function<GrabPlace()> ScenePhysics::checkOfPlace(int robot, const PlaceWish& wish, Grab::SelfDepth selfDepth) const {
    return checkWith(robot, std::move(selfDepth), [wish](const Grab& grab, const GrabScene& scene, const std::vector<double>& joints) { return grab.lookAtPlace(scene, joints, wish, false); });
}

std::function<GrabPlace()> ScenePhysics::checkRightBelow(int robot, Grab::SelfDepth selfDepth) const {
    return checkWith(robot, std::move(selfDepth), [](const Grab& grab, const GrabScene& scene, const std::vector<double>& joints) { return grab.lookRightBelow(scene, joints); });
}

std::function<GrabPlace()> ScenePhysics::checkWith(int robot, Grab::SelfDepth selfDepth, Look look) const {
    const Grabbing* const grabbing = grabbingOf(robot);
    const std::optional<GrabScene> scene = grabbing ? grabScene(robot, grabbing->thing) : std::nullopt;
    if (!scene) return {};
    Grabbing own = *grabbing;
    own.grab.measureSelfDepthWith(std::move(selfDepth));
    return [own = std::move(own), look = std::move(look), world = scene->world, arm = scene->arm, body = scene->thing, handle = scene->handle, owners = run_->ownerOfBody,
            joints = leadOf(robot, run_->robots.at(robot)).joints] {
        GrabPlace place = look(own.grab, {world, arm, body, handle}, joints);
        refuseToStandOnRobots(place, owners);
        return place;
    };
}

void ScenePhysics::putAt(int robot, const GrabPlace& place, Grab::Doing onTheWay) {
    const auto grabbing = grabs_.find(robot);
    if (grabbing == grabs_.end()) return;
    const std::optional<GrabScene> scene = grabScene(robot, grabbing->second.thing);
    if (scene) grabbing->second.grab.putAt(*scene, leadOf(robot, run_->robots.at(robot)).joints, place, onTheWay);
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
        if (grabbing.grab.isMoving()) jobs.lead(robot, grabbing.grab.joints(), MadeBy::Grab);
    }
}

void ScenePhysics::beginUnlessOn(const SceneLayout& placed) {
    if (run_) return;
    SceneLayout atWork = placed;
    for (const auto& [part, joints] : jobs.jointsOfOthers()) atWork.find(part)->joints = joints;
    std::vector<double> followerJoints = jobs.jointsOfFollower().value_or(armLead_.joints);
    for (Part& part : atWork.parts) {
        if (!part.robot) continue;
        std::vector<double>& joints = part.followsArm ? followerJoints : part.joints;
        joints = jointsAtStart(part.id, joints);
        if (recorder_) recorder_->startsAt(part.id, joints);
    }
    if (recorder_) recorder_->beginsWithPlay();
    SceneBodies bodies = bodiesOf(atWork, followerJoints);
    run_ = Run{physics::Playback(std::move(bodies.world)), std::move(bodies.bodyOfPart), std::move(bodies.movingPieces),
               std::move(bodies.robots), std::move(bodies.ownerOfBody), std::move(bodies.handleOfBody), std::move(bodies.pads)};
    for (const Part& part : placed.parts) {
        const auto robot = run_->robots.find(part.id);
        const bool isHeld = robot != run_->robots.end() && !part.motorGoals.empty() && part.motorGoals.size() == part.joints.size();
        if (!isHeld) continue;
        heldAtStart_[part.id] = {part.joints, part.motorGoals, part.jointsMadeBy};
        const std::vector<double> told = leadOf(part.id, robot->second).joints;
        std::vector<double> aims = part.joints;
        for (size_t i = 0; i < aims.size(); ++i) {
            if (isSameAngle(told[i], part.motorGoals[i])) aims[i] = part.motorGoals[i];
        }
        robot->second.arm.beginAiming(aims);
    }
    for (auto& [part, robot] : run_->robots) {
        const ArmLead lead = leadOf(part, robot);
        noteWhatIsLed(part, lead);
        const auto held = heldAtStart_.find(part);
        const bool isHeldAsPlaced = held != heldAtStart_.end() && !lead.isMeasured && lead.joints == held->second.motorGoals;
        robot.madeBy = makerOfMoves(part, lead, !robot.leadAsPlaced);
        if (isHeldAsPlaced) robot.madeBy = worseOf(robot.madeBy, held->second.madeBy);
        robot.toldBefore = lead.joints;
    }
    noteWhereAllIs();
}

int ScenePhysics::stepsIn(double seconds) {
    const double kRoundingInSteps = 1e-6;
    double& shown = run_->shareOfStepShown;
    shown += seconds * physics::World::kStepsPerSecond;
    int steps = 0;
    for (; shown > 1 + kRoundingInSteps; shown -= 1) ++steps;
    if (shown > 1 - kRoundingInSteps) shown = 1;
    return steps;
}

void ScenePhysics::goOn(double seconds) {
    stepsOfPicture_ = std::max(stepsIn(seconds), 1);
    run_->playback.advance(seconds, [this](physics::World& world) {
        run_->pads.noteTouches(world);
        jobs.advance(physics::World::kStepSeconds, [&](int part) { return run_->robots.at(part).arm.jointsIn(world); });
        stepGrabs();
        if (recorder_) recordStep(world);
        for (auto& [part, robot] : run_->robots) {
            const ArmLead lead = leadOf(part, robot);
            noteWhatIsLed(part, lead);
            const MadeBy maker = makerOfMoves(part, lead, !robot.leadAsPlaced);
            const bool isToldAnew = std::exchange(robot.toldBefore, lead.joints) != lead.joints || lead.isMeasured;
            if (isToldAnew || !isHandOrSliders(maker)) robot.madeBy = maker;
            if (recorder_) recorder_->told(part, lead, isHandOrSliders(robot.madeBy) ? makerToRecord(part, lead, !robot.leadAsPlaced) : robot.madeBy);
            robot.arm.beforeStep(world, lead);
        }
        if (recorder_) recorder_->stepIsDone();
        if (again_) ++again_->step;
    });
    run_->pads.noteTouches(run_->playback.world());
    run_->pads.bringPicturesUpToDate();
    run_->seconds += seconds;
    secondsNotPaused_ += seconds;
    for (auto& [part, left] : leftByGrab_) {
        const auto robot = run_->robots.find(part);
        if (robot == run_->robots.end()) continue;
        left.stands = robot->second.arm.jointsShown(run_->playback);
        left.isFollower = !robot->second.leadAsPlaced;
    }
    const bool wasTold = again_ && again_->step >= again_->recorded->steps;
    if (wasTold && again_->step - again_->recorded->steps < kLongestPictureSteps) run_->isPlaying = false;
    noteWhereAllIs();
    noteWhoTippedOver();
}

Mat4 ScenePhysics::placeOfBody(int body) const {
    const physics::World& world = run_->playback.world();
    const bool wouldOnlyAddRounding = world.isAsleep(body);
    return physics::matrixOf(wouldOnlyAddRounding ? world.pose(body) : run_->playback.shownPose(body));
}

void ScenePhysics::noteWhereAllIs() {
    moved_.clear();
    for (const auto& [part, robot] : run_->robots) {
        if (robot.leadAsPlaced) robotJoints_[part] = robot.arm.jointsShown(run_->playback);
    }
    for (const auto& [part, body] : run_->bodyOfPart) {
        const auto robot = run_->robots.find(part);
        const bool isHeldWherePlaced = robot != run_->robots.end() && !robot->second.leadAsPlaced && armLead_.isMeasured;
        if (isHeldWherePlaced) continue;
        moved_[part] = placeOfBody(body);
    }
    for (const auto& [part, piece] : run_->movingPieces) opened_[part] = {placeOfBody(piece.body), piece.shareIn(run_->playback.world())};
}

void ScenePhysics::noteWhoTippedOver() {
    const double kTippedRadians = 10 * kRadiansPerDegree;
    for (const auto& [part, robot] : run_->robots) {
        const bool isKnown = std::count(tippedOver_.begin(), tippedOver_.end(), part) > 0;
        if (!isKnown && robot.arm.leansMoreThanPlacedRadians(run_->playback.world()) > kTippedRadians) tippedOver_.push_back(part);
    }
}

// Keep and Reset must not end this: the pose that Grab left could then be recorded as one of the sliders and played on the real arm.
void ScenePhysics::noteWhatIsLed(int part, const ArmLead& lead) {
    const Grabbing* const grabbing = grabbingOf(part);
    if (grabbing && grabbing->grab.isMoving()) {
        leftByGrab_[part].lead = lead.joints;
        return;
    }
    if (jobs.isLedByRecording(part)) return;
    const auto left = leftByGrab_.find(part);
    if (left == leftByGrab_.end()) return;
    const bool isWhereGrabLeftIt = areSameAngles(lead.joints, left->second.lead) || areSameAngles(lead.joints, left->second.stands);
    if (lead.isMeasured || !isWhereGrabLeftIt) leftByGrab_.erase(left);
}

void ScenePhysics::noteWhatIsLedWithoutPhysics() {
    const std::map<int, LeftByGrab> allLeft = leftByGrab_;
    for (const auto& [part, left] : allLeft) {
        if (std::optional<std::vector<double>> atWork = jobs.jointsOf(part)) {
            noteWhatIsLed(part, {std::move(*atWork), false, jobs.makerOf(part)});
        } else if (left.isFollower) {
            noteWhatIsLed(part, armLead_);
        }
    }
}

MadeBy ScenePhysics::makerOfMoves(int part, const ArmLead& lead, bool isFollower) const {
    const Grabbing* const grabbing = grabbingOf(part);
    if (grabbing && grabbing->grab.isMoving()) return MadeBy::Grab;
    if (jobs.isLedByRecording(part)) return MadeBy::Recording;
    if (leftByGrab_.count(part)) return MadeBy::Grab;
    const bool isLedBySession = isFollower && !jobs.isLed(part) && followerIsLedBy != MadeBy::Nothing;
    return isLedBySession ? worseOf(lead.madeBy, followerIsLedBy) : lead.madeBy;
}

MadeBy ScenePhysics::makerToRecord(int part, const ArmLead& lead, bool isFollower) const {
    const MadeBy maker = makerOfMoves(part, lead, isFollower);
    if (!isHandOrSliders(maker)) return maker;
    if (jobs.isLed(part)) return MadeBy::Sliders;
    return isFollower ? followerIsLedBy : MadeBy::Nothing;
}

MadeBy ScenePhysics::makerOfPose(const Part& robot) const {
    if (replay_) return MadeBy::Recording;
    const bool isShownAsLed = robot.followsArm && !armJoints();
    if (run_ && !isShownAsLed && run_->robots.count(robot.id)) return run_->robots.at(robot.id).madeBy;
    if (const std::optional<std::vector<double>> atWork = jobs.jointsOf(robot.id)) return makerOfMoves(robot.id, {*atWork, false, jobs.makerOf(robot.id)}, robot.followsArm);
    return robot.followsArm ? makerOfMoves(robot.id, armLead_, true) : robot.jointsMadeBy;
}

std::vector<double> ScenePhysics::jointsAtStart(int part, const std::vector<double>& usual) const {
    if (!again_) return usual;
    const size_t i = again_->recorded->indexOf(part);
    const std::vector<double>& start = again_->recorded->parts[i].start;
    if (!start.empty()) return start;
    const std::optional<ArmLead> told = again_->recorded->leadAt(i, 0);
    return told ? told->joints : usual;
}

SceneLayout ScenePhysics::startOf(const RecordedWorld& recorded) {
    SceneLayout start = recorded.scene.layout;
    if (recorded.beganWithPlay) return start;
    for (size_t i = 0; i < start.parts.size(); ++i) {
        const RecordedWorld::OfPart& of = recorded.parts[i];
        Part& part = start.parts[i];
        if (!of.place.isEmpty()) part = standingAt(physics::matrixOf(recorded.placeAt(i, 0)), part, start.floorZ, Standing::Exactly);
        if (!of.opening.isEmpty()) part.opening.share = std::clamp(of.opening.between(0)[7], 0.0, 1.0);
    }
    return start;
}

bool ScenePhysics::record(const std::filesystem::path& file, const SceneLayout& placed, const SavedView& view, std::string& error) {
    recorder_.emplace();
    recordingTrouble_.clear();
    notRecordedYet_ = 0;
    if (!recorder_->begin(file, {placed, view}, error)) {
        recordingTrouble_ = error;
        recorder_.reset();
        return false;
    }
    if (!run_) noteWhatIsLedWithoutPhysics();
    const Part* const arm = placed.arm();
    const MadeBy firstPose = arm ? makerOfPose(*arm) : MadeBy::Nothing;
    if (followerIsLedBy != MadeBy::Nothing) {
        recorder_->followerIsMadeBy(followerIsLedBy);
    } else if (!isHandOrSliders(firstPose)) {
        recorder_->followerBeginsAtPoseOf(firstPose);
    }
    if (!run_) return true;
    for (const auto& [part, robot] : run_->robots) recorder_->startsAt(part, robot.arm.jointsIn(run_->playback.world()));
    return true;
}

void ScenePhysics::recordStep(const physics::World& world) {
    for (const auto& [part, body] : run_->bodyOfPart) recorder_->isAt(part, world.pose(body));
    for (const auto& [part, piece] : run_->movingPieces) recorder_->isOpen(part, world.pose(piece.body), piece.shareIn(world));
    for (const auto& [part, robot] : run_->robots) recorder_->hasJoints(part, robot.arm.jointsIn(world));
}

void ScenePhysics::recordWithoutPhysics(double seconds) {
    notRecordedYet_ += seconds;
    const int followerId = recorder_->follower();
    const std::optional<std::vector<double>> followerAtWork = jobs.jointsOfFollower();
    ArmLead follower = followerAtWork ? ArmLead{*followerAtWork, armLead_.isMeasured, jobs.makerOf(followerId), std::nullopt, jobs.isAsRealArm(followerId)} : armLead_;
    const auto isTold = [&](int part, const ArmLead& lead) {
        noteWhatIsLed(part, lead);
        recorder_->told(part, lead, makerToRecord(part, lead, part == followerId));
    };
    const RobotJoints others = jobs.jointsOfOthers();
    int stepsOfPicture = 0;
    for (; notRecordedYet_ >= physics::World::kStepSeconds; notRecordedYet_ -= physics::World::kStepSeconds) ++stepsOfPicture;
    if (!follower.isMeasured) follower.stepsUntilNext = stepsOfPicture;
    for (int step = 0; step < stepsOfPicture; ++step) {
        for (const auto& [part, joints] : others) isTold(part, {joints, false, jobs.makerOf(part), stepsOfPicture, jobs.isAsRealArm(part)});
        if (followerId != 0) isTold(followerId, follower);
        recorder_->stepIsDone();
    }
}

void ScenePhysics::finishRecording() {
    if (!recorder_) return;
    if (run_) recordStep(run_->playback.world());
    recorder_->finish(recordingTrouble_);
    recorder_.reset();
}

void ScenePhysics::replay(std::shared_ptr<const RecordedWorld> recorded) {
    reset();
    replay_ = Replay{std::move(recorded), 0, true, std::nullopt};
    worldSeconds_ = secondsNotPaused_ = 0;
    ++timesJumped_;
    showReplay();
}

void ScenePhysics::runAgain(std::shared_ptr<const RecordedWorld> recorded, const SceneLayout& start) {
    reset();
    again_ = Again{std::move(recorded)};
    play(start);
}

void ScenePhysics::goTo(double seconds) {
    if (!replay_) return;
    const double before = std::exchange(replay_->seconds, std::clamp(seconds, 0.0, replay_->recorded->seconds()));
    const bool isNext = replay_->seconds >= before && replay_->seconds <= before + kLongestCatchUpSeconds * std::max(timeSpeed, 1.0);
    if (!isNext) ++timesJumped_;
    worldSeconds_ = secondsNotPaused_ = replay_->seconds;
    showReplay();
}

void ScenePhysics::showReplay() {
    const RecordedWorld& recorded = *replay_->recorded;
    const double step = replay_->seconds * physics::World::kStepsPerSecond;
    moved_.clear();
    opened_.clear();
    robotJoints_.clear();
    for (size_t i = 0; i < recorded.parts.size(); ++i) {
        const RecordedWorld::OfPart& of = recorded.parts[i];
        const Part& part = recorded.scene.layout.parts[i];
        if (!of.place.isEmpty()) moved_[part.id] = physics::matrixOf(recorded.placeAt(i, step));
        if (!of.opening.isEmpty()) opened_[part.id] = {physics::matrixOf(recorded.openedAt(i, step)), of.opening.between(step)[7]};
        if (!part.robot || (of.joints.isEmpty() && of.told.isEmpty())) continue;
        std::vector<double> joints = of.joints.isEmpty() ? recorded.leadAt(i, static_cast<long>(step))->joints : of.joints.between(step);
        if (part.followsArm) {
            replay_->followerJoints = std::move(joints);
        } else {
            robotJoints_[part.id] = std::move(joints);
        }
    }
}
