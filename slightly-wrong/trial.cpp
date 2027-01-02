#include "trial.h"

#include <algorithm>
#include <cmath>

#include "control_part.h"
#include "openable_part.h"
#include "physics/openable.h"

namespace {

auto& hingesOf(physics::World& world);
auto& piecesOf(physics::World& world);

template <auto hinges, auto pieces>
struct InsideOfWorld {
    friend auto& hingesOf(physics::World& world) { return world.*hinges; }
    friend auto& piecesOf(physics::World& world) { return world.*pieces; }
};
template struct InsideOfWorld<&physics::World::hinges_, &physics::World::pieces_>;

const double kSoftBottomMetres = 0.0003;
const Vec3 kBetweenFingertipsInGripper{-0.003, 0, -0.092};

physics::ShapePtr standingOn(const physics::Shape& box, double share) {
    const Vec3 half = box.half;
    std::vector<physics::Plane> planes{{{0, 0, 1}, half.z}, {{0, 0, -1}, half.z}};
    for (const double side : {-1.0, 1.0}) {
        planes.push_back({{side, 0, 0}, half.x});
        planes.push_back({{0, side, 0}, half.y});
        for (const bool isAlongX : {true, false}) {
            const double halfSide = isAlongX ? half.x : half.y, inset = (1 - share) * halfSide;
            const double size = std::hypot(inset, kSoftBottomMetres);
            const double outward = side * kSoftBottomMetres / size, down = -inset / size;
            const Vec3 normal = isAlongX ? Vec3{outward, 0, down} : Vec3{0, outward, down};
            planes.push_back({normal, std::fabs(outward) * share * halfSide - down * half.z});
        }
    }
    return physics::polytope(planes);
}

void movePart(Part& part, double x, double y, double turn) {
    part.xMetres += x, part.yMetres += y, part.turnDegrees.z += turn;
}

void makePartWrong(Part& part, const Errors& errors) {
    movePart(part, errors.moveXMetres, errors.moveYMetres, errors.turnDegrees);
    part.densityKgPerM3 *= errors.weightTimes;
    if (errors.frictionOnPlastic >= 0) part.friction = errors.frictionOnPlastic * errors.frictionOnPlastic / kPlastic.friction;
    if (errors.widerMetres != 0) {
        if (isControl(part)) {
            giveControlSize(part, controlSizeOf(part) + errors.widerMetres);
        } else {
            part.sizeMetres.x += errors.widerMetres, part.sizeMetres.y += errors.widerMetres;
        }
    }
    if (errors.ownForceShare >= 0 && isControl(part)) {
        const physics::ControlRange range = physics::resistancesOf(*controlKindOf(part.shape));
        part.resistance = range.least * std::pow(range.most / range.least, errors.ownForceShare);
    }
}

SceneLayout wrongLayout(const Subject& subject, const Errors& errors) {
    SceneLayout layout = subject.layout;
    makePartWrong(*layout.find(subject.thing), errors);
    if (subject.other) movePart(*layout.find(*subject.other), errors.moveOtherXMetres, errors.moveOtherYMetres, errors.turnOtherDegrees);
    for (Part& part : layout.parts) {
        if (part.followsArm) part.upMetres -= errors.tableUpMetres;
    }
    return layout;
}

}

const SceneWithArm& program() {
    static const SceneWithArm once(true);
    return once;
}

SceneLayout defaultWorld(const std::string& name) {
    static const std::atomic<bool> isNotCancelled{false};
    SavedScene scene;
    std::string error;
    if (!openScene(std::filesystem::path(TEST_DEFAULT_WORLDS) / name, program().layout.arm()->robot, 1, isNotCancelled, scene, error)) {
        std::fprintf(stderr, "%s: %s\n", name.c_str(), error.c_str());
        std::exit(1);
    }
    return scene.layout;
}

int partCalled(const SceneLayout& layout, const std::string& name) {
    const auto found = std::find_if(layout.parts.begin(), layout.parts.end(), [&](const Part& part) { return part.name == name; });
    if (found == layout.parts.end()) {
        std::fprintf(stderr, "there is no part called %s\n", name.c_str());
        std::exit(1);
    }
    return found->id;
}

double tiltDegreesBetween(const physics::Pose& a, const physics::Pose& b) {
    return std::acos(std::clamp(dot(mat3Of(a.turn).z, mat3Of(b.turn).z), -1.0, 1.0)) / kRadiansPerDegree;
}

Trial::Trial(const Subject& subject, const Errors& errors)
    : subject_{wrongLayout(subject, errors), subject.thing, subject.other}, armOffDegrees_(errors.armOffDegrees),
      armAtStart_(modelJointsFor(program().arm, kFoldedPose)), bodies_(bodiesOf(subject_.layout, armAtStart_)) {
    const Part& thing = *subject_.layout.find(subject_.thing);
    robot_ = &bodies_.robots.at(subject_.layout.arm()->id);
    if (const auto found = bodies_.movingPieces.find(subject_.thing); found != bodies_.movingPieces.end()) moving_ = &found->second;
    body_ = moving_ ? moving_->base : bodies_.bodyOfPart.at(subject_.thing);
    if (subject_.other) otherBody_ = bodies_.bodyOfPart.at(*subject_.other);
    if (isOpenable(thing)) handle_ = physics::openable(formOf(thing), physicsOf(thing), thing.opening.moves).handle;
    makeWrong(errors);
    if (isOpenable(thing)) run_.fullyOpen = formOf(thing).highest;
    run_.begin = now();
    shareBefore_ = run_.begin.share;
}

Trial::~Trial() = default;

void Trial::makeWrong(const Errors& errors) {
    const ArmInWorld& arm = robot_->arm.inWorld();
    physics::Motor& jaw = *hingesOf(bodies_.world)[arm.hingeOfJoint[arm.jawJoint]].motor;
    jaw.torquePerVolt *= errors.squeezeTimes, jaw.ohms /= errors.squeezeTimes;

    const Part& thing = *subject_.layout.find(subject_.thing);
    if (errors.ownForceShare >= 0 && isOpenable(thing)) {
        const double kLight = 0.5, kStiff = 5;
        physics::HingeFriction& friction = hingesOf(bodies_.world)[moving_->hinge].friction;
        const double times = kLight * std::pow(kStiff / kLight, errors.ownForceShare);
        friction.dry *= times, friction.perLoad *= times;
    }
    const auto isBox = [&](int part) { return subject_.layout.find(part)->shape == PartShape::Box; };
    if (errors.standsOnShare < 1) {
        for (auto& piece : piecesOf(bodies_.world)) {
            const bool isMeant = (piece.body == body_ && isBox(subject_.thing)) || (subject_.other && piece.body == otherBody_ && isBox(*subject_.other));
            if (isMeant) piece.shape = standingOn(*piece.shape, errors.standsOnShare);
        }
    }
}

void Trial::step(const Joints& lead) {
    Joints wrong = lead;
    for (int k = 0; k < kJointCount; ++k) wrong[modelJointOf(k)] += armOffDegrees_[k] * kRadiansPerDegree;
    if (film_) recordStep();
    const ArmLead asRecordingsPlay{std::move(wrong), false, MadeBy::Recording, 1};
    if (film_) film_->told(subject_.layout.arm()->id, asRecordingsPlay, MadeBy::Recording);
    robot_->arm.beforeStep(bodies_.world, asRecordingsPlay);
    bodies_.world.step();
    if (film_) film_->stepIsDone();

    const double newtons = armOnThingNewtons();
    run_.mostArmOnThingNewtons = std::max(run_.mostArmOnThingNewtons, newtons);
    if (newtons > 0 && !run_.firstTouchSeconds) run_.firstTouchSeconds = steps_ * kStep;
    if (moving_) {
        const double share = moving_->shareIn(bodies_.world);
        if (share > run_.mostShare) run_.mostShare = share, run_.stepOfMostShare = steps_ + 1;
        const Part& thing = *subject_.layout.find(subject_.thing);
        stepsOn_ = isControl(thing) && isOnAt(thing, share) ? stepsOn_ + 1 : 0;
        run_.mostStepsOn = std::max(run_.mostStepsOn, stepsOn_);
        run_.endShareSpeed = (share - shareBefore_) / kStep;
        shareBefore_ = share;
    }
    if (++steps_ % kStepsPerMoment == 0) run_.moments.push_back(now());
}

Run Trial::finish() {
    run_.end = now();
    for (const physics::Touch& touch : bodies_.world.touches()) {
        run_.thingTouchesOther |= std::minmax(touch.bodyA, touch.bodyB) == std::minmax(body_, otherBody_);
    }
    if (film_) {
        recordStep();
        std::string error;
        if (!film_->finish(error)) std::fprintf(stderr, "%s\n", error.c_str());
        film_.reset();
    }
    return run_;
}

Moment Trial::now() const {
    const physics::World& world = bodies_.world;
    Moment moment;
    moment.arm = robot_->arm.jointsIn(world);
    moment.thing = world.pose(body_);
    if (otherBody_ >= 0) moment.other = world.pose(otherBody_);
    if (moving_) moment.share = moving_->shareIn(world);
    moment.armOnThingNewtons = armOnThingNewtons();
    moment.jaw = moment.arm[modelJointOf(kGripper)];
    if (handle_) {
        const physics::Pose gripper = world.pose(robot_->arm.inWorld().bodyOfLink[program().arm.gripperLink]);
        const Vec3 fingertips = (gripper * physics::Pose{kBetweenFingertipsInGripper, {}}).position;
        moment.handleFromFingertipsMetres = length((world.pose(moving_->body) * *handle_).position - fingertips);
    }
    return moment;
}

double Trial::armOnThingNewtons() const {
    const std::vector<int>& links = robot_->arm.inWorld().bodyOfLink;
    const auto isArm = [&](int body) { return std::count(links.begin(), links.end(), body) > 0; };
    const auto isThing = [&](int body) { return body == body_ || (moving_ && body == moving_->body); };
    double newtons = 0;
    for (const physics::Touch& touch : bodies_.world.touches()) {
        if ((isThing(touch.bodyA) && isArm(touch.bodyB)) || (isThing(touch.bodyB) && isArm(touch.bodyA))) newtons += touch.forceNewtons;
    }
    return newtons;
}

bool Trial::filmTo(const std::filesystem::path& file, std::string& error) {
    film_ = std::make_unique<WorldRecorder>();
    if (!film_->begin(file, {subject_.layout, {}}, error)) return film_.reset(), false;
    film_->startsAt(subject_.layout.arm()->id, robot_->arm.jointsIn(bodies_.world));
    return true;
}

void Trial::recordStep() {
    for (const auto& [part, body] : bodies_.bodyOfPart) film_->isAt(part, bodies_.world.pose(body));
    for (const auto& [part, piece] : bodies_.movingPieces) film_->isOpen(part, bodies_.world.pose(piece.body), piece.shareIn(bodies_.world));
    for (const auto& [part, robot] : bodies_.robots) film_->hasJoints(part, robot.arm.jointsIn(bodies_.world));
}
