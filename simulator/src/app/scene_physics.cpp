#include "scene_physics.h"

#include <algorithm>
#include <tuple>
#include <utility>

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

physics::BodyPlan bodyOfRobot(const Part& part, const physics::Pose& pose) {
    const RobotModel& model = *part.robot;
    const std::vector<Mat4> links = model.linkPoses(part.joints);
    physics::BodyPlan plan;
    for (const RobotModel::Piece& piece : model.pieces) {
        const physics::Hull& hull = model.hullOf(piece);
        const Mat4 partFromHull = links[piece.link] * piece.linkFromMesh * translation(hull.middle);
        plan.pieces.push_back({physics::shapeOf(hull), physics::poseOf(partFromHull), physicsOf(kPlastic)});
    }
    plan.pose = pose;
    return plan;
}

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
            return ofShape(physics::table(part.sizeMetres, kTableCornerRadiusMetres));
        case PartShape::Stl:
            return bodyOfStl(part, pose, stlShapes);
        case PartShape::Robot:
            return bodyOfRobot(part, pose);
    }
}

}

SceneBodies bodiesOf(const SceneLayout& placed, const std::vector<double>& armJoints) {
    SceneBodies bodies{physics::World({{0, 0, -placed.gravityMetresPerSecond2}}), {}, {}};
    bodies.world.add(physics::bodyOf(physics::floorBelow(), {{0, 0, placed.floorZ}, {}}, physicsOf(kTableTop),
                                     physics::Motion::Still));
    StlShapes stlShapes;
    for (const Part& part : placed.parts) {
        if (part.followsArm) continue;
        const bool canMove = !part.isAnchored && !part.robot;
        physics::BodyPlan plan = bodyOf(part, placed.floorZ, stlShapes);
        plan.motion = canMove ? physics::Motion::Free : physics::Motion::Still;
        const int body = bodies.world.add(plan);
        if (canMove) bodies.bodyOfPart[part.id] = body;
    }
    if (const Part* const arm = placed.arm(); arm && !armJoints.empty()) {
        const RobotModel& model = *arm->robot;
        const physics::Pose base = physics::poseOf(worldFromPart(*arm, placed.floorZ));
        bodies.arm = addArm(bodies.world, *model.robot, model.armPieces.get(), base, armJoints);
    }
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

void ScenePhysics::stop() {
    waitingFor_ = WaitingFor::Nothing;
    run_.reset();
    moved_.clear();
}

void ScenePhysics::letTimePass(double realSeconds) {
    const double kLongestPictureSeconds = 0.1;  // After a hitch things go on from where they are, and don't leap.
    if (isPlaying()) goOn(std::min(realSeconds, kLongestPictureSeconds) * timeSpeed);
}

void ScenePhysics::followClock(double now) {
    letTimePass(now - std::exchange(clock_, now));
}

std::optional<std::vector<double>> ScenePhysics::armJoints() const {
    if (!run_ || !run_->arm || (armLead_.isMeasured && !run_->isPlaying)) return std::nullopt;
    return run_->arm->jointsShown(run_->playback);
}

std::vector<double> ScenePhysics::motorLoads() const {
    return run_ && run_->arm ? run_->arm->loads() : std::vector<double>{};
}

void ScenePhysics::beginUnlessOn(const SceneLayout& placed) {
    if (run_) return;
    SceneBodies bodies = bodiesOf(placed, armLead_.joints);
    run_ = Run{physics::Playback(std::move(bodies.world)), std::move(bodies.bodyOfPart), {}};
    if (bodies.arm) run_->arm.emplace(std::move(*bodies.arm), armLead_.joints);
    noteWhereAllIs();
}

void ScenePhysics::goOn(double seconds) {
    run_->playback.advance(seconds, [this](physics::World& world) {
        if (run_->arm) run_->arm->beforeStep(world, armLead_);
    });
    run_->seconds += seconds;
    noteWhereAllIs();
}

void ScenePhysics::noteWhereAllIs() {
    const physics::World& world = run_->playback.world();
    for (const auto& [part, body] : run_->bodyOfPart) {
        // What is at rest is where it is. Worked out as between two steps it would change by its last bits.
        moved_[part] = physics::matrixOf(world.isAsleep(body) ? world.pose(body) : run_->playback.shownPose(body));
    }
}
