#include "world.h"

#include <algorithm>
#include <map>
#include <numeric>

#include "solver_limits.h"
#include "step_solver.h"

namespace physics {

namespace {

const double kStillSpeed = 0.003;
const double kStillSecondsUntilAsleep = 0.5;

void updateOverload(Hinge& hinge) {
    Overload& overload = hinge.overload;
    if (!hinge.motor || !hinge.motor->protection) {
        overload = {};
        return;
    }
    const OverloadProtection& plan = *hinge.motor->protection;
    const double goalStep = hinge.goal.angle - overload.goalAngleBefore;
    const bool newGoalMovesOn = goalStep * overload.newGoalStep > 0;
    if (newGoalMovesOn || std::fabs(hinge.goal.angle - overload.goalAngle) > plan.newGoalRadians) {
        overload = {};
        overload.goalAngle = overload.goalAngleBefore = hinge.goal.angle;
        overload.newGoalStep = goalStep;
        return;
    }
    overload.goalAngleBefore = hinge.goal.angle;
    overload.newGoalStep = 0;
    if (!overload.protection) {
        overload.seconds = std::fabs(hinge.drive) > plan.aboveDrive ? overload.seconds + World::kStepSeconds : 0;
        if (overload.seconds < plan.afterSeconds - World::kStepSeconds / 2) return;
        overload.protection = {std::fabs(hinge.drive), 0};
    }
    Overload::Protection& protection = *overload.protection;
    protection.seconds += World::kStepSeconds;
    const double fallenShare = protection.seconds < plan.fallSeconds ? protection.seconds / plan.fallSeconds : 1;
    const double falling = protection.driveBefore + (plan.driveLeft - protection.driveBefore) * fallenShare;
    overload.maxDrive = std::max(plan.driveLeft, std::min(overload.maxDrive, falling));
}

}

Mass massOf(const std::vector<Piece>& pieces) {
    Mass mass;
    for (const Piece& piece : pieces) {
        const Shape& shape = *piece.shape;
        const Mass own = ofDensity(piece.material.density, {shape.volume, shape.centreOfMass, shape.inertiaPerDensity});
        mass = combined(mass, movedBy(own, piece.pose));
    }
    return mass;
}

BodyPlan bodyOf(ShapePtr shape, const Pose& pose, const Material& material, Motion motion) {
    BodyPlan plan;
    plan.motion = motion;
    plan.pieces = {{std::move(shape), {}, material}};
    plan.pose = pose;
    return plan;
}

int World::add(const BodyPlan& plan) {
    Body body;
    body.motion = plan.motion;
    if (plan.motion == Motion::OnPath) body.path = plan.path;
    const Pose start = body.path ? body.path(seconds()) : plan.pose;
    if (plan.motion == Motion::Free) {
        const Mass mass = plan.mass ? *plan.mass : massOf(plan.pieces);
        const PrincipalAxes axes = principalAxesOf(mass.inertia);
        body.planInBody = inverseOf(Pose{mass.centre, axes.turn});
        body.mass = mass.kg;
        body.inverseMass = 1 / mass.kg;
        body.inertia = axes.inertia;
        body.inverseInertia = {1 / axes.inertia.x, 1 / axes.inertia.y, 1 / axes.inertia.z};
        body.hasUniformInertia = axes.inertia.x == axes.inertia.y && axes.inertia.y == axes.inertia.z;
        const Vec3 inertia = axes.inertia;
        const auto [least, most] = std::minmax({inertia.x, inertia.y, inertia.z});
        const Shape& first = *plan.pieces[0].shape;
        body.isRoundCylinder = plan.pieces.size() == 1 && first.kind == Shape::Kind::Cylinder && first.half.x == first.half.y;
        const double kSlender = 20;
        if (most > kSlender * least) {
            body.longAxis = inertia.x == least ? Vec3{1, 0, 0} : inertia.y == least ? Vec3{0, 1, 0} : Vec3{0, 0, 1};
        }
        body.velocity = plan.velocity;
        body.spin = plan.spin;
    }
    const Pose own = start * inverseOf(body.planInBody);
    body.position = body.positionBefore = own.position;
    body.turn = body.turnBefore = own.turn;

    const int number = bodyCount();
    body.firstPiece = static_cast<int>(pieces_.size());
    body.smallestSide = 1e300;
    for (const Piece& piece : plan.pieces) {
        const Pose inBody = body.planInBody * piece.pose;
        pieces_.push_back({number, piece.shape, inBody.position, mat3Of(inBody.turn), piece.material});
        body.reach = std::max(body.reach, length(inBody.position) + piece.shape->coreReach + piece.shape->margin);
        body.smallestSide = std::min(body.smallestSide, piece.shape->smallestSide);
    }
    bodies_.push_back(std::move(body));
    return number;
}

int World::addSupply(const PowerSupply& supply) {
    supplies_.push_back({supply, supply.volts});
    return static_cast<int>(supplies_.size()) - 1;
}

void World::updateSupplyVolts() {
    if (supplies_.empty()) return;
    std::vector<double> ampsPerVolt(supplies_.size()), ampsFromTurning(supplies_.size());
    for (const Hinge& hinge : hinges_) {
        if (hinge.supply < 0 || !hinge.motor) continue;
        const double driveAmpsPerVolt = hinge.drive * hinge.motor->ampsPerVolt();
        ampsPerVolt[hinge.supply] += driveAmpsPerVolt * hinge.drive;
        ampsFromTurning[hinge.supply] += driveAmpsPerVolt * hinge.speed / hinge.motor->speedPerVolt;
    }
    for (size_t i = 0; i < supplies_.size(); ++i) {
        const PowerSupply& plan = supplies_[i].plan;
        supplies_[i].volts = std::clamp((plan.volts + plan.ohms * ampsFromTurning[i]) / (1 + plan.ohms * ampsPerVolt[i]), 0.0, plan.volts);
    }
    for (Hinge& hinge : hinges_) {
        if (hinge.supply >= 0 && hinge.motor) hinge.motor->volts = supplies_[hinge.supply].volts;
    }
}

void World::protectMotors() {
    for (Hinge& hinge : hinges_) {
        const double before = hinge.overload.maxDrive;
        updateOverload(hinge);
        if (hinge.overload.maxDrive != before) wake(hinge.body);
    }
}

int World::addHinge(const HingePlan& plan) {
    Body& a = bodies_[plan.bodyA];
    Body& b = bodies_[plan.bodyB];
    if (plan.bodyA == plan.bodyB || a.motion == Motion::OnPath || b.motion != Motion::Free || isInTree(b)) return -1;
    const bool isFirstOnBase = (a.motion == Motion::Free || a.isHeld) && !isInTree(a);
    if (isFirstOnBase) a.isTreeBase = true;
    Hinge hinge;
    hinge.body = plan.bodyB;
    hinge.parentHinge = a.hinge;
    hinge.firstHingeOfTree = hingeCount();
    hinge.slides = plan.slides;
    if (a.hinge >= 0) {
        hinge.baseBody = hinges_[a.hinge].baseBody;
        hinge.firstHingeOfTree = hinges_[a.hinge].firstHingeOfTree;
    } else if (a.isTreeBase) {
        hinge.baseBody = plan.bodyA;
        for (const Hinge& other : hinges_) {
            if (other.baseBody == hinge.baseBody) hinge.firstHingeOfTree = other.firstHingeOfTree;
        }
    }
    hinge.poseInParent = isInTree(a) ? a.planInBody * plan.hingeInA : pose(plan.bodyA) * plan.hingeInA;
    hinge.bodyInHinge = inverseOf(b.planInBody * plan.hingeInB);
    hinge.mass = b.mass;
    hinge.inertia = b.inertia;
    hinge.lowest = plan.lowest;
    hinge.highest = plan.highest;
    hinge.motor = plan.motor;
    hinge.supply = plan.supply;
    hinge.friction = plan.friction;
    hinge.spring = plan.spring;
    hinge.angle = hinge.angleBefore = plan.angle;
    hinge.speed = plan.speed;
    hinge.goal.angle = plan.angle;
    b.hinge = hingeCount();
    b.parentBody = plan.bodyA;
    hinges_.push_back(hinge);

    std::vector<int> above;
    for (int i = b.hinge; i >= 0; i = hinges_[i].parentHinge) above.insert(above.begin(), i);
    placeOnHinges(above);
    return b.hinge;
}

std::vector<Linkage> World::linkagesOf(const std::vector<int>& hinges) {
    std::map<int, std::vector<int>> trees;
    for (int hinge : hinges) trees[hinges_[hinge].firstHingeOfTree].push_back(hinge);
    std::vector<Linkage> linkages;
    linkages.reserve(trees.size());
    for (auto& [tree, own] : trees) {
        std::optional<TreeBase> base;
        if (const int number = hinges_[tree].baseBody; number >= 0) {
            const Body& body = bodies_[number];
            base = {number, {body.position, body.turn}, body.motion == Motion::Still, {body.velocity, body.spin}, body.mass, body.inertia};
        }
        linkages.emplace_back(hinges_, std::move(own), base, settings_.gravity, kSubstepSeconds);
    }
    return linkages;
}

void World::placeOnHinges(const std::vector<int>& hinges) {
    for (const Linkage& linkage : linkagesOf(hinges)) {
        for (int link = linkage.firstHinge(); link < linkage.count(); ++link) {
            Body& body = bodies_[linkage.bodyOf(link)];
            body.position = body.positionBefore = linkage.pose(link).position;
            body.turn = body.turnBefore = linkage.pose(link).turn;
            body.velocity = linkage.twist(link).velocity;
            body.spin = linkage.twist(link).spin;
        }
    }
}

void World::releaseTouchedJaws() {
    for (const Contact& contact : contacts_) {
        for (const int body : {contact.bodyA, contact.bodyB}) {
            if (contact.touches && givesWay(bodies_[body])) hinges_[bodies_[body].hinge].isOnPath = false;
        }
    }
}

int World::treeOf(int body) const {
    while (bodies_[body].parentBody >= 0) body = bodies_[body].parentBody;
    return body;
}

void World::wake(int body) {
    bodies_[body].isAsleep = false;
    bodies_[body].stillSeconds = 0;
}

void World::setGoal(int hinge, const Goal& goal) {
    Hinge& own = hinges_[hinge];
    if (goal.angle != own.goal.angle || goal.speed != own.goal.speed) wake(own.body);
    own.goal = goal;
}

void World::setMotor(int hinge, const Motor& motor) {
    hinges_[hinge].motor = motor;
    wake(hinges_[hinge].body);
}

void World::setOnPath(int hinge, bool isOnPath) {
    if (hinges_[hinge].isOnPath == isOnPath) return;
    hinges_[hinge].isOnPath = isOnPath;
    updateBodiesOnPath();
    wake(hinges_[hinge].body);
}

void World::setGivesWay(int hinge, bool givesWay) {
    hinges_[hinge].givesWay = givesWay;
    updateBodiesOnPath();
}

bool World::isTouched(int hinge) const {
    const int body = hinges_[hinge].body;
    return std::any_of(contacts_.begin(), contacts_.end(), [&](const Contact& contact) {
        return contact.touches && (contact.bodyA == body || contact.bodyB == body);
    });
}

void World::updateBodiesOnPath() {
    for (const Hinge& each : hinges_) {
        const bool isAboveOnPath = each.parentHinge >= 0 ? bodies_[hinges_[each.parentHinge].body].isOnPath
                                                   : each.baseBody < 0 || bodies_[each.baseBody].motion == Motion::Still;
        bodies_[each.body].isOnPath = each.isOnPath && !each.givesWay && isAboveOnPath;
    }
}

void World::holdAt(int body, const Pose& pose) {
    Body& held = bodies_[body];
    if ((held.motion != Motion::Free && !held.isHeld) || held.hinge >= 0) return;
    const Pose target = pose * inverseOf(held.planInBody);
    held.motion = Motion::Still;
    held.isHeld = true;
    held.isAsleep = false;
    held.position = held.positionBefore = target.position;
    held.turn = held.turnBefore = target.turn;
    held.velocity = held.spin = {};
    wakeTreeOn(body);
    for (const Contact& contact : contacts_) {
        if (contact.bodyA == body) wake(contact.bodyB);
        if (contact.bodyB == body) wake(contact.bodyA);
    }
}

void World::letGo(int body) {
    Body& own = bodies_[body];
    if (!own.isHeld) return;
    own.motion = Motion::Free;
    own.isHeld = false;
    wake(body);
    wakeTreeOn(body);
}

void World::wakeTreeOn(int base) {
    std::vector<int> treeHinges;
    for (int i = 0; i < hingeCount(); ++i) {
        if (hinges_[i].baseBody == base) {
            treeHinges.push_back(i);
            wake(hinges_[i].body);
        }
    }
    placeOnHinges(treeHinges);
    updateBodiesOnPath();
}

void World::putAt(int hinge, double angle) {
    Hinge& own = hinges_[hinge];
    own.angle = own.angleBefore = own.goal.angle = angle;
    own.speed = own.goal.speed = own.endStopImpulse = own.dryFrictionImpulse = 0;
    own.overload = {};
    std::vector<int> all(hinges_.size());
    std::iota(all.begin(), all.end(), 0);
    placeOnHinges(all);
    wake(own.body);
}

double World::torqueAtStandstill(int hinge, double drive) const {
    const Hinge& stored = hinges_[hinge];
    if (!stored.motor) return 0;
    const double supplyOhms = stored.supply >= 0 ? supplies_[stored.supply].plan.ohms : 0;
    const double shareOfVolts = 1 / (1 + supplyOhms * stored.motor->ampsPerVolt());
    return std::max(0.0, stored.motor->stallTorque() * drive * shareOfVolts * (1 - stored.friction.perLoad) - stored.friction.dry);
}

Pose World::pose(int body) const {
    const Body& stored = bodies_[body];
    return Pose{stored.position, stored.turn} * stored.planInBody;
}

Pose World::poseBefore(int body) const {
    const Body& found = bodies_[body];
    return Pose{found.positionBefore, found.turnBefore} * found.planInBody;
}

std::vector<Touch> World::touches() const {
    std::vector<Touch> found;
    for (const Contact& contact : contacts_) {
        if (contact.sinceSeconds < 0) continue;
        Touch touch;
        touch.bodyA = contact.bodyA;
        touch.bodyB = contact.bodyB;
        touch.normal = contact.normal;
        touch.sinceSeconds = contact.sinceSeconds;
        touch.gapMetres = 1e300;
        Vec3 sum;
        double pushed = 0;
        for (int i = 0; i < contact.points.count; ++i) {
            const TouchPoint& push = contact.points[i];
            touch.gapMetres = std::min(touch.gapMetres, push.gap);
            sum = sum + bodies_[contact.bodyA].position + push.armA;
            pushed += push.normalImpulse;
        }
        touch.point = sum * (1.0 / contact.points.count);
        touch.forceNewtons = pushed / kSubstepSeconds;
        found.push_back(touch);
    }
    return found;
}

std::vector<PressedPoint> World::pressedPoints() const {
    std::vector<PressedPoint> found;
    for (const Contact& contact : contacts_) {
        const Body &a = bodies_[contact.bodyA], &b = bodies_[contact.bodyB];
        for (const TouchPoint& push : contact.points) {
            if (push.normalImpulse <= 0) continue;
            const Vec3 separationVelocity = b.velocity + cross(b.spin, push.armB) - a.velocity - cross(a.spin, push.armA);
            found.push_back({contact.bodyA, contact.bodyB, (a.position + push.armA + b.position + push.armB) * 0.5, contact.normal,
                             push.normalImpulse / kSubstepSeconds, push.frictionImpulse * (1 / kSubstepSeconds), contact.friction,
                             separationVelocity - contact.normal * dot(separationVelocity, contact.normal), contact.pieceA, contact.pieceB});
        }
    }
    return found;
}

void World::step() {
    protectMotors();
    setVelocitiesAlongPaths();
    endPassingOnceApart();
    pushPassingThingsApart();
    std::vector<MovingShape> pieces = movingPieces();
    std::vector<NearPair> nearPairs = pairsThatAreNear(pieces);
    std::vector<double> expectedTravels;
    for (const Body& body : bodies_) expectedTravels.push_back(maxTravelInStep(body));
    std::vector<SearchState> searches(bodies_.size());
    for (int substep = 0; substep < kSubsteps;) {
        if (substep > 0) pieces = movingPieces();
        findContacts(nearPairs, pieces, searches, substep);
        letPassCrushedArms();
        releaseTouchedJaws();
        wakeTouched();
        substep = StepSolver(*this, substep, searches).runUntilSearchIsDue();
    }
    stopWhatPassedThrough(nearPairs, expectedTravels);
    ++steps_;
    for (Body& body : bodies_) {
        if (!body.path) continue;
        const Pose there = body.path(seconds());
        body.position = there.position;
        body.turn = normalized(there.turn);
    }
    if (settings_.letsThingsSleep) putStillThingsToSleep();
}

void World::setVelocitiesAlongPaths() {
    for (Hinge& hinge : hinges_) hinge.angleBefore = hinge.angle;
    for (Body& body : bodies_) {
        body.positionBefore = body.position;
        body.turnBefore = body.turn;
        if (!body.path) continue;
        const Pose next = body.path((steps_ + 1) * kStepSeconds);
        body.velocity = (next.position - body.position) * kStepsPerSecond;
        body.spin = rotationVectorBetween(body.turn, normalized(next.turn)) * kStepsPerSecond;
    }
}

MovingShape World::moving(const PlacedPiece& piece) const {
    const Body& body = bodies_[piece.body];
    const Mat3 turn = mat3Of(body.turn);
    return {{piece.shape.get(), body.position + turn * piece.position, turn * piece.turn}, body.position, body.velocity,
            body.spin};
}

double World::maxTravelInStep(const Body& body) const {
    const double fallMetres = length(settings_.gravity) * kStepSeconds * kStepSeconds;
    return (length(body.velocity) + length(body.spin) * body.reach) * kStepSeconds + fallMetres;
}

std::vector<MovingShape> World::movingPieces() const {
    std::vector<MovingShape> moving;
    moving.reserve(pieces_.size());
    Mat3 turn;
    for (size_t i = 0; i < pieces_.size(); ++i) {
        const PlacedPiece& piece = pieces_[i];
        const Body& body = bodies_[piece.body];
        if (i == 0 || piece.body != pieces_[i - 1].body) turn = mat3Of(body.turn);
        moving.push_back({{piece.shape.get(), body.position + turn * piece.position, turn * piece.turn}, body.position,
                          body.velocity, body.spin});
    }
    return moving;
}

std::vector<int> World::touchingGroups() const {
    std::vector<int> group(bodies_.size());
    std::iota(group.begin(), group.end(), 0);
    const auto leaderOf = [&](int body) {
        while (group[body] != body) body = group[body] = group[group[body]];
        return body;
    };
    const auto join = [&](int bodyA, int bodyB) {
        const int a = leaderOf(bodyA), b = leaderOf(bodyB);
        group[std::max(a, b)] = std::min(a, b);
    };
    for (const Contact& contact : contacts_) {
        const bool bothFree =
            bodies_[contact.bodyA].motion == Motion::Free && bodies_[contact.bodyB].motion == Motion::Free;
        if (contact.touches && bothFree) join(contact.bodyA, contact.bodyB);
    }
    for (const Hinge& hinge : hinges_) {
        const int above = hinge.parentHinge >= 0 ? hinges_[hinge.parentHinge].body : hinge.baseBody;
        if (above >= 0 && bodies_[above].motion == Motion::Free) join(hinge.body, above);
    }
    for (int body = 0; body < bodyCount(); ++body) group[body] = leaderOf(body);
    return group;
}

void World::wakeTouched() {
    const std::vector<int> group = touchingGroups();
    std::vector<bool> isAwake(bodies_.size(), false);
    for (int body = 0; body < bodyCount(); ++body) {
        const Body& candidate = bodies_[body];
        if (candidate.motion == Motion::Free && !candidate.isAsleep && candidate.stillSeconds == 0) isAwake[group[body]] = true;
    }
    for (const Contact& contact : contacts_) {
        if (!contact.touches) continue;
        for (const auto& [pusher, other] : {std::pair(contact.bodyA, contact.bodyB), std::pair(contact.bodyB, contact.bodyA)}) {
            if (bodies_[pusher].motion != Motion::OnPath || !isMoving(bodies_[pusher])) continue;
            isAwake[group[other]] = true;
            bodies_[other].stillSeconds = 0;
        }
    }
    for (int body = 0; body < bodyCount(); ++body) {
        if (bodies_[body].isAsleep && isAwake[group[body]]) wake(body);
    }
}

void World::putStillThingsToSleep() {
    const std::vector<int> leaderOfGroup = touchingGroups();
    std::vector<double> stillSecondsOfGroup(bodies_.size(), 1e300);
    for (int i = 0; i < bodyCount(); ++i) {
        Body& body = bodies_[i];
        if (body.motion != Motion::Free) continue;
        const double fastest = length(body.velocity) + length(body.spin) * body.reach;
        body.stillSeconds = fastest < kStillSpeed ? body.stillSeconds + kStepSeconds : 0;
        stillSecondsOfGroup[leaderOfGroup[i]] = std::min(stillSecondsOfGroup[leaderOfGroup[i]], body.stillSeconds);
    }
    for (int i = 0; i < bodyCount(); ++i) {
        Body& body = bodies_[i];
        if (body.motion != Motion::Free || body.isAsleep || stillSecondsOfGroup[leaderOfGroup[i]] < kStillSecondsUntilAsleep) continue;
        body.isAsleep = true;
        body.velocity = body.spin = {};
        if (body.hinge >= 0) hinges_[body.hinge].speed = 0;
    }
}

void Playback::advance(double seconds, const std::function<void(World&)>& beforeStep) {
    const double kRoundingInSteps = 1e-6;
    shownShareOfStep_ += seconds * World::kStepsPerSecond;
    while (shownShareOfStep_ > 1 + kRoundingInSteps) {
        if (beforeStep) beforeStep(world_);
        world_.step();
        shownShareOfStep_ -= 1;
    }
    if (shownShareOfStep_ > 1 - kRoundingInSteps) shownShareOfStep_ = 1;
}

Pose Playback::shownPose(int body) const {
    return between(world_.poseBefore(body), world_.pose(body), shownShareOfStep_);
}

double Playback::shownAngle(int hinge) const {
    const double before = world_.angleBefore(hinge);
    return before + (world_.angle(hinge) - before) * shownShareOfStep_;
}

}
