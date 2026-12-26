#include "scene_physics.h"

#include <algorithm>
#include <utility>

namespace {

physics::ShapePtr shapeIfAny(const Part& part) {
    switch (part.shape) {
        case PartShape::Box:
            return physics::box(part.sizeMetres);
        case PartShape::Ball:
            return physics::ball(part.sizeMetres);
        case PartShape::Cylinder:
            return physics::cylinder(part.sizeMetres);
        case PartShape::Table:
            return physics::table(part.sizeMetres, kTableCornerRadiusMetres);
        case PartShape::Stl:
        case PartShape::Robot:
            return nullptr;
    }
}

}

SceneBodies bodiesOf(const SceneLayout& placed) {
    SceneBodies bodies{physics::World({{0, 0, -placed.gravityMetresPerSecond2}}), {}};
    bodies.world.add(physics::bodyOf(physics::floorBelow(), {{0, 0, placed.floorZ}, {}}, physicsOf(kTableTop),
                                     physics::Motion::Still));
    for (const Part& part : placed.parts) {
        const physics::ShapePtr shape = shapeIfAny(part);
        if (!shape) continue;
        const physics::Pose pose = physics::poseOf(worldFromPart(part, placed.floorZ));
        const physics::Motion motion = part.isAnchored ? physics::Motion::Still : physics::Motion::Free;
        const int body = bodies.world.add(physics::bodyOf(shape, pose, physicsOf(part), motion));
        if (!part.isAnchored) bodies.bodyOfPart[part.id] = body;
    }
    return bodies;
}

void ScenePhysics::play(const SceneLayout& placed) {
    beginUnlessOn(placed);
    run_->isPlaying = true;
}

void ScenePhysics::pause() {
    if (run_) run_->isPlaying = false;
}

void ScenePhysics::step(const SceneLayout& placed) {
    const double kPictureSeconds = 1.0 / 60;
    beginUnlessOn(placed);
    run_->isPlaying = false;
    goOn(kPictureSeconds);
}

void ScenePhysics::stop() {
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

void ScenePhysics::beginUnlessOn(const SceneLayout& placed) {
    if (run_) return;
    SceneBodies bodies = bodiesOf(placed);
    run_ = Run{physics::Playback(std::move(bodies.world)), std::move(bodies.bodyOfPart)};
    noteWhereAllIs();
}

void ScenePhysics::goOn(double seconds) {
    run_->playback.advance(seconds);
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
