#include "step_solver.h"

#include <algorithm>
#include <numeric>

#include "solver_limits.h"

namespace physics {

namespace {

const double kMaxArmContactNewtons = 100;
const double kMaxWedgedContactNewtons = 50;
const int kRelaxationRounds = 2;
const double kFastTurnRadians = 0.05;
const double kMaxRadiansPerRotation = 0.1;
const double kSimilarMassRatio = 1.5;
const double kToleratedShareOfAllowedDepth = 0.03;
const int kMaxRoundsUntilSolved = 16;

Mat3 tensorInRoom(const Mat3& turn, Vec3 diagonal) { return scaledColumns(turn, diagonal) * transposed(turn); }

Quat rotatedWithoutTorque(const Quat& turn, Vec3 angularMomentum, Vec3 inverseInertia, double seconds) {
    const double inverse[3]{inverseInertia.x, inverseInertia.y, inverseInertia.z};
    int symmetryAxis = 0;
    double asymmetry = 1e300;
    for (int i = 0; i < 3; ++i) {
        const double difference = std::fabs(inverse[(i + 1) % 3] - inverse[(i + 2) % 3]);
        if (difference < asymmetry) {
            asymmetry = difference;
            symmetryAxis = i;
        }
    }
    const int first = (symmetryAxis + 1) % 3, second = (symmetryAxis + 2) % 3;
    Quat now = turn;
    const auto turnAbout = [&](int axis, double time) {
        const Vec3 ownMomentum = intoAxesOf(mat3Of(now), angularMomentum);
        const double angle = (axis == 0   ? ownMomentum.x
                              : axis == 1 ? ownMomentum.y
                                          : ownMomentum.z) *
                             (inverse[axis] - inverse[first]) * time;
        now = now * turnAlong({axis == 0 ? angle : 0, axis == 1 ? angle : 0, axis == 2 ? angle : 0});
    };
    const double perSecond = inverse[symmetryAxis] - inverse[first];
    const double radiansSquared = dot(angularMomentum, angularMomentum) * perSecond * perSecond * seconds * seconds;
    const bool needsSeveral = asymmetry > 0 && radiansSquared > kMaxRadiansPerRotation * kMaxRadiansPerRotation;
    const int rotations =
        needsSeveral ? static_cast<int>(std::min(std::ceil(std::sqrt(radiansSquared) / kMaxRadiansPerRotation), 100.0)) : 1;
    const double secondsEach = needsSeveral ? seconds / rotations : seconds;
    for (int i = 0; i < rotations; ++i) {
        if (asymmetry > 0) turnAbout(second, secondsEach / 2);
        turnAbout(symmetryAxis, secondsEach);
        if (asymmetry > 0) turnAbout(second, secondsEach / 2);
    }
    return normalized(turnAlong(angularMomentum * (inverse[first] * seconds)) * now);
}

class DisjointSets {
public:
    explicit DisjointSets(size_t count) : parents_(count) { std::iota(parents_.begin(), parents_.end(), 0); }

    int leaderOf(int item) {
        while (parents_[item] != item) item = parents_[item] = parents_[parents_[item]];
        return item;
    }
    void join(int item, int into) { parents_[leaderOf(item)] = leaderOf(into); }

private:
    std::vector<int> parents_;
};

const SoftContact& contactSpring() {
    static const SoftContact spring = softContactForSubstep();
    return spring;
}

}

StepSolver::Buffers& StepSolver::reusedBuffers() {
    thread_local Buffers buffers;
    return buffers;
}

StepSolver::StepSolver(World& world, int firstSubstep, std::vector<World::SearchState>& searches, Buffers& buffers)
    : world_(world),
      bodies_(world.bodies_),
      searches_(searches),
      firstSubstep_(firstSubstep),
      substep_(firstSubstep),
      solverBodies_(buffers.solverBodies),
      contacts_(buffers.contacts),
      rows_(buffers.rows),
      groups_(buffers.groups),
      isSqueezed_(buffers.isSqueezed),
      touchesHinged_(buffers.touchesHinged),
      isFast_(buffers.isFast),
      motionBefore_(buffers.motionBefore),
      hits_(buffers.hits),
      pressedGroups_(buffers.pressedGroups),
      memberOfBody_(buffers.memberOfBody),
      members_(buffers.members),
      gainedByLeader_(buffers.gainedByLeader) {
    setUpBodies();
    setUpLinkages();
    setUpContacts();
    groupContactsByBodies();
    findSqueezedAndHingeTouchingBodies();

    motionBefore_.assign(bodies_.size(), {});
    isFast_.assign(bodies_.size(), false);
    memberOfBody_.assign(bodies_.size(), -1);
    members_.clear();
}

int StepSolver::runUntilSearchIsDue() {
    for (; !isSearchDue_ && substep_ < kSubsteps; ++substep_) runSubstep();
    if (isSearchDue_) updateSearches();
    storeVelocities();
    storeContacts();
    return substep_;
}

void StepSolver::runSubstep() {
    applyGravity();
    world_.updateSupplyVolts();
    rememberMotion();
    prepareContactsOfLinkagesThat([](Linkage& linkage) { return linkage.begin(), true; });
    measureApproachSpeeds();
    applyImpulsesOfLastSubstep();
    updateSaturatedMotors();

    const bool kSeparatesOverlaps = true;
    solveOnceForAll(kSeparatesOverlaps);
    solveMoreIfSqueezed(kSeparatesOverlaps);

    moveLinkages();
    moveBodiesWithoutHinges();
    prepareContactsOfSlenderBodies();
    updateSaturatedMotors();

    for (int round = 0; round < kRelaxationRounds; ++round) {
        solveOnceForAll(!kSeparatesOverlaps);
        applyEndStopsAndFriction();
    }
    solveMoreIfSqueezed(!kSeparatesOverlaps);

    findHits();
    bounceHits();
    removeEnergyGainedByBounces();
    for (Linkage& linkage : linkages_) linkage.end(!hits_.empty());
    if (hasUndrivenLinkage_) removeEnergyGainedOnHinges();
    forgetImpulsesOfHits();
    markDueSearches();
}

void StepSolver::setUpBodies() {
    solverBodies_.assign(bodies_.size(), {});
    for (size_t i = 0; i < bodies_.size(); ++i) {
        const Body& body = bodies_[i];
        SolverBody& solverBody = solverBodies_[i];
        solverBody.velocity = body.velocity;
        solverBody.spin = body.spin;
        solverBody.isFree = body.motion == Motion::Free && !body.isAsleep;
        if (!solverBody.isFree) continue;
        solverBody.inverseMass = body.inverseMass;
        solverBody.inverseInertia = tensorInRoom(mat3Of(body.turn), body.inverseInertia);
        if (World::isInTree(body)) continue;
        solverBody.isSlender = World::isSlender(body) && dot(body.spin, body.spin) > 0;
        if (solverBody.isSlender) solverBody.longAxis = solverBody.longAxisAtSearch = mat3Of(body.turn) * body.longAxis;
        solverBody.isRound = body.isRoundCylinder;
    }
}

void StepSolver::setUpLinkages() {
    std::vector<int> awakeHinges;
    for (int i = 0; i < world_.hingeCount(); ++i) {
        if (solverBodies_[world_.hinges_[i].body].isFree) awakeHinges.push_back(i);
    }
    linkages_ = world_.linkagesOf(awakeHinges);
    for (Linkage& linkage : linkages_) {
        hasUndrivenLinkage_ |= !linkage.isDriven();
        for (int link = linkage.firstLinkWithBody(); link < linkage.count(); ++link) {
            solverBodies_[linkage.bodyOf(link)].linkage = &linkage;
            solverBodies_[linkage.bodyOf(link)].link = link;
        }
    }
}

void StepSolver::setUpContacts() {
    contacts_.clear();
    rows_.clear();
    for (size_t i = 0; i < world_.contacts_.size(); ++i) {
        const World::Contact& stored = world_.contacts_[i];
        if (solverBodies_[stored.bodyA].isFree || solverBodies_[stored.bodyB].isFree) setUpContact(stored, static_cast<int>(i));
    }
    const bool isAnyCalm = std::any_of(contacts_.begin(), contacts_.end(), [](const SolverContact& contact) { return contact.isCalm; });
    if (isAnyCalm) keepCalmOnlyInUndisturbedHeaps();
}

void StepSolver::setUpContact(const World::Contact& stored, int contactIndex) {
    SolverBody& a = solverBodies_[stored.bodyA];
    SolverBody& b = solverBodies_[stored.bodyB];
    SolverContact& contact = contacts_.emplace_back();
    contact.bodyA = stored.bodyA;
    contact.bodyB = stored.bodyB;
    contact.contactIndex = contactIndex;
    contact.firstRow = static_cast<int>(rows_.size());
    contact.rowCount = stored.points.count;
    contact.normal = stored.normal;
    contact.tangent1 = normalize(cross(contact.normal, std::fabs(contact.normal.x) < 0.6 ? Vec3{1, 0, 0} : Vec3{0, 1, 0}));
    contact.tangent2 = cross(contact.normal, contact.tangent1);
    contact.friction = stored.friction;
    contact.restitution = stored.restitution;
    contact.rollingLeverMetres = stored.rollingLeverMetres;
    contact.isOnEdge = stored.isOnEdge;
    contact.isHinged = a.linkage || b.linkage;
    contact.maxImpulse = maxImpulseOf(stored);
    if (contact.rollingLeverMetres > 0) contact.rollingImpulse = stored.rollingImpulse;

    const double maxRelativeSpeed = length(a.velocity - b.velocity) + length(a.spin) * bodies_[contact.bodyA].reach +
                                    length(b.spin) * bodies_[contact.bodyB].reach;
    contact.mayBounce = maxRelativeSpeed > kMinBounceSpeed / 2;
    contact.isCalm = contact.isHinged && !contact.mayBounce && length(a.velocity) + length(b.velocity) < kMinBounceSpeed / 2;

    for (const World::TouchPoint& point : stored.points) {
        ContactRow& row = rows_.emplace_back();
        row.armAAtSearch = point.armA;
        row.armBAtSearch = point.armB;
        row.gapAtSearch = point.gap;
        row.normalImpulse = point.normalImpulse;
        row.frictionImpulse1 = dot(point.frictionImpulse, contact.tangent1);
        row.frictionImpulse2 = dot(point.frictionImpulse, contact.tangent2);
    }
    if (!contact.isHinged) prepare(contact, &rows_[contact.firstRow], a, b);
    a.isNearSomething = b.isNearSomething = true;
}

double StepSolver::maxImpulseOf(const World::Contact& stored) const {
    const std::vector<std::pair<int, int>>& wedged = world_.wedgedBodies_;
    const std::pair<int, int> both = std::minmax({stored.bodyA, stored.bodyB});
    if (std::find(wedged.begin(), wedged.end(), both) != wedged.end()) return kMaxWedgedContactNewtons * kSubstepSeconds;

    const int bodyInWay = world_.bodyInWayOfArmOnPath(stored.bodyA, stored.bodyB);
    const bool cannotGetOutOfWay = bodyInWay >= 0 && bodies_[world_.treeOf(bodyInWay)].motion == Motion::Still;
    const bool isTouchedByJaw = world_.givesWay(bodies_[stored.bodyA]) || world_.givesWay(bodies_[stored.bodyB]);
    return cannotGetOutOfWay || isTouchedByJaw ? kMaxArmContactNewtons * kSubstepSeconds : INFINITY;
}

void StepSolver::keepCalmOnlyInUndisturbedHeaps() {
    DisjointSets heaps(bodies_.size());
    for (const SolverContact& contact : contacts_) {
        if (solverBodies_[contact.bodyA].isFree && solverBodies_[contact.bodyB].isFree) heaps.join(contact.bodyA, contact.bodyB);
    }
    const auto heapOf = [&](const SolverContact& contact) {
        return heaps.leaderOf(solverBodies_[contact.bodyA].isFree ? contact.bodyA : contact.bodyB);
    };
    std::vector<bool> isDisturbed(bodies_.size());
    for (const SolverContact& contact : contacts_) {
        if (contact.mayBounce) isDisturbed[heapOf(contact)] = true;
    }
    for (SolverContact& contact : contacts_) contact.isCalm = contact.isCalm && !isDisturbed[heapOf(contact)];
}

void StepSolver::groupContactsByBodies() {
    const auto comesFirst = [](const SolverContact& x, const SolverContact& y) {
        return x.bodyA != y.bodyA ? x.bodyA < y.bodyA : x.bodyB < y.bodyB;
    };
    if (!std::is_sorted(contacts_.begin(), contacts_.end(), comesFirst)) std::stable_sort(contacts_.begin(), contacts_.end(), comesFirst);

    groups_.clear();
    for (SolverContact& contact : contacts_) {
        const bool isOfLastGroup =
            !groups_.empty() && groups_.back().first->bodyA == contact.bodyA && groups_.back().first->bodyB == contact.bodyB;
        if (isOfLastGroup) {
            ++groups_.back().last;
            continue;
        }
        const double smallestSide = std::min(bodies_[contact.bodyA].smallestSide, bodies_[contact.bodyB].smallestSide);
        const double speedTolerance = kToleratedShareOfAllowedDepth * allowedDepth(smallestSide) / kSubstepSeconds;
        groups_.push_back({&contact, &contact + 1, rows_.data(), solverBodies_[contact.bodyA], solverBodies_[contact.bodyB],
                           speedTolerance, -1, -1});
    }
}

void StepSolver::findSqueezedAndHingeTouchingBodies() {
    const auto isMuchLighter = [](const SolverBody& body, const SolverBody& other) {
        return body.isFree && other.isFree && body.inverseMass > kSimilarMassRatio * other.inverseMass;
    };
    isSqueezed_.assign(bodies_.size(), false);
    touchesHinged_.assign(bodies_.size(), false);
    for (const BodyPairContacts& group : groups_) {
        const int bodyA = group.first->bodyA, bodyB = group.first->bodyB;
        if (group.isHinged()) {
            if (group.a.isFree) touchesHinged_[bodyA] = true;
            if (group.b.isFree) touchesHinged_[bodyB] = true;
        } else {
            if (isMuchLighter(group.a, group.b)) isSqueezed_[bodyA] = true;
            if (isMuchLighter(group.b, group.a)) isSqueezed_[bodyB] = true;
        }
    }
}

void StepSolver::applyGravity() {
    for (SolverBody& solverBody : solverBodies_) {
        limitSpinAboutLength(solverBody);
        solverBody.isPushed = false;
        if (solverBody.isFree && !solverBody.linkage)
            solverBody.velocity = solverBody.velocity + world_.settings_.gravity * kSubstepSeconds;
    }
}

void StepSolver::rememberMotion() {
    for (size_t i = 0; i < solverBodies_.size(); ++i) {
        const SolverBody& solverBody = solverBodies_[i];
        isFast_[i] = false;
        if (!solverBody.isFree || !solverBody.isNearSomething || solverBody.linkage) continue;
        motionBefore_[i] = {solverBody.velocity, solverBody.spin, bodies_[i].turn};
        isFast_[i] = dot(solverBody.spin, solverBody.spin) * kSubstepSeconds * kSubstepSeconds > kFastTurnRadians * kFastTurnRadians;
    }
}

template <typename HasChanged>
void StepSolver::prepareContactsOfLinkagesThat(const HasChanged& hasChanged) {
    std::vector<const Linkage*> changed;
    for (Linkage& linkage : linkages_) {
        if (hasChanged(linkage)) changed.push_back(&linkage);
    }
    if (changed.empty()) return;
    const auto isOnChanged = [&](const SolverBody& solverBody) {
        return solverBody.linkage && std::find(changed.begin(), changed.end(), solverBody.linkage) != changed.end();
    };
    for (SolverContact& contact : contacts_) {
        const SolverBody &a = solverBodies_[contact.bodyA], &b = solverBodies_[contact.bodyB];
        if (isOnChanged(a) || isOnChanged(b)) prepare(contact, &rows_[contact.firstRow], a, b);
    }
}

void StepSolver::updateSaturatedMotors() {
    prepareContactsOfLinkagesThat([](Linkage& linkage) { return linkage.updateSaturatedMotors(); });
}

void StepSolver::measureApproachSpeeds() {
    for (SolverContact& contact : contacts_) {
        if (!contact.mayBounce) continue;
        SolverBody &a = solverBodies_[contact.bodyA], &b = solverBodies_[contact.bodyB];
        a.readApproachVelocity();
        b.readApproachVelocity();
        for (int i = 0; i < contact.rowCount; ++i) {
            ContactRow& row = rows_[contact.firstRow + i];
            row.approachSpeed = contact.separationSpeed(row, a, b);
        }
    }
}

void StepSolver::applyImpulsesOfLastSubstep() {
    for (SolverContact& contact : contacts_) {
        SolverBody &a = solverBodies_[contact.bodyA], &b = solverBodies_[contact.bodyB];
        a.applyAngularImpulse(contact.rollingImpulse * -1, b);
        b.applyAngularImpulse(contact.rollingImpulse, a);
        for (int i = 0; i < contact.rowCount; ++i) {
            const ContactRow& row = rows_[contact.firstRow + i];
            const Vec3 total =
                contact.normal * row.normalImpulse + contact.tangent1 * row.frictionImpulse1 + contact.tangent2 * row.frictionImpulse2;
            a.applyImpulseAt(total, row.armA, -1, b);
            b.applyImpulseAt(total, row.armB, 1, a);
        }
    }
}

void StepSolver::solveOnceForAll(bool separatesOverlaps) {
    for (const BodyPairContacts& group : groups_) solve(group, contactSpring(), separatesOverlaps, substep_ * kSubstepSeconds);
}

void StepSolver::solveMoreIfSqueezed(bool separatesOverlaps) {
    bool isAnyUnsolved = std::any_of(groups_.begin(), groups_.end(), [&](const BodyPairContacts& group) {
        const bool isAnySqueezed = isSqueezed_[group.first->bodyA] || isSqueezed_[group.first->bodyB];
        return isAnySqueezed && !group.isHinged() && isUnsolved(group);
    });
    if (!isAnyUnsolved) return;
    for (BodyPairContacts& group : groups_) group.pushCountWhenSolvedA = group.pushCountWhenSolvedB = -1;
    for (int round = 1; isAnyUnsolved && round < kMaxRoundsUntilSolved; ++round) {
        isAnyUnsolved = false;
        for (BodyPairContacts& group : groups_) {
            if (!stillNeedsSolving(group)) continue;
            solve(group, contactSpring(), separatesOverlaps, substep_ * kSubstepSeconds);
            isAnyUnsolved = true;
        }
        applyEndStopsAndFriction();
    }
}

void StepSolver::applyEndStopsAndFriction() {
    for (Linkage& linkage : linkages_) linkage.applyEndStopsAndFriction();
}

void StepSolver::moveLinkages() {
    for (Linkage& linkage : linkages_) {
        linkage.applyEndStopsAndFriction();
        bool isPushed = false;
        for (int link = linkage.firstLinkWithBody(); link < linkage.count(); ++link) {
            isPushed |= solverBodies_[linkage.bodyOf(link)].isPushed;
        }
        linkage.move(isPushed);
        for (int link = linkage.firstLinkWithBody(); link < linkage.count(); ++link) {
            Body& body = bodies_[linkage.bodyOf(link)];
            SolverBody& solverBody = solverBodies_[linkage.bodyOf(link)];
            const Pose moved = linkage.pose(link);
            solverBody.movedSinceSearch = solverBody.movedSinceSearch + moved.position - body.position;
            solverBody.turnedSinceSearch = solverBody.turnedSinceSearch + rotationVectorBetween(body.turn, moved.turn);
            body.position = moved.position;
            body.turn = moved.turn;
        }
    }
}

void StepSolver::moveBodiesWithoutHinges() {
    for (size_t i = 0; i < solverBodies_.size(); ++i) {
        SolverBody& solverBody = solverBodies_[i];
        Body& body = bodies_[i];
        if ((!solverBody.isFree && body.motion != Motion::OnPath) || solverBody.linkage) continue;
        Vec3 moved = solverBody.velocity * kSubstepSeconds;
        const bool fallsFreely = solverBody.isFree && !solverBody.isPushed;
        if (fallsFreely) moved = moved - world_.settings_.gravity * (kSubstepSeconds * kSubstepSeconds / 2);
        solverBody.movedSinceSearch = solverBody.movedSinceSearch + moved;
        body.position = body.position + moved;
        rotate(body, solverBody);
        if (solverBody.isSlender) followLongAxis(body, solverBody);
    }
}

void StepSolver::rotate(Body& body, SolverBody& solverBody) const {
    const bool mayWobble = solverBody.isFree && !body.hasUniformInertia && dot(solverBody.spin, solverBody.spin) > 1e-4;
    if (!mayWobble) {
        solverBody.turnedSinceSearch = solverBody.turnedSinceSearch + solverBody.spin * kSubstepSeconds;
        body.turn = normalized(turnAlong(solverBody.spin * kSubstepSeconds) * body.turn);
        return;
    }
    const Vec3 angularMomentum = tensorInRoom(mat3Of(body.turn), body.inertia) * solverBody.spin;
    const Quat turned = rotatedWithoutTorque(body.turn, angularMomentum, body.inverseInertia, kSubstepSeconds);
    solverBody.turnedSinceSearch = solverBody.turnedSinceSearch + rotationVectorBetween(body.turn, turned);
    body.turn = turned;
    solverBody.spin = tensorInRoom(mat3Of(body.turn), body.inverseInertia) * angularMomentum;
}

void StepSolver::followLongAxis(const Body& body, SolverBody& solverBody) const {
    const Mat3 turn = mat3Of(body.turn);
    solverBody.inverseInertia = tensorInRoom(turn, body.inverseInertia);
    solverBody.longAxis = turn * body.longAxis;
    const Vec3 across = cross(solverBody.longAxisAtSearch, solverBody.longAxis);
    const double cosine = dot(solverBody.longAxisAtSearch, solverBody.longAxis);
    solverBody.swungSinceSearch = mat3Of(normalized({1 + cosine, across.x, across.y, across.z}));
}

void StepSolver::prepareContactsOfSlenderBodies() {
    for (SolverContact& contact : contacts_) {
        const SolverBody &a = solverBodies_[contact.bodyA], &b = solverBodies_[contact.bodyB];
        if (a.isSlender || b.isSlender) prepare(contact, &rows_[contact.firstRow], a, b);
    }
}

void StepSolver::findHits() {
    hits_.clear();
    pressedGroups_.clear();
    for (const BodyPairContacts& group : groups_) {
        if (isHit(group)) {
            hits_.push_back(&group);
            continue;
        }
        if (!isFast_[group.first->bodyA] && !isFast_[group.first->bodyB]) continue;
        if ((group.a.isPushed && group.b.isPushed) || isPressing(group)) pressedGroups_.push_back(&group);
    }
    pressedGroups_.insert(pressedGroups_.begin(), hits_.begin(), hits_.end());
    const bool kIncludesHinged = true;
    groupByEnergy(pressedGroups_, !kIncludesHinged);
}

void StepSolver::bounceHits() {
    const int kMaxRounds = 8;
    bool isChanging = true;
    for (int round = 0; isChanging && round < kMaxRounds; ++round) {
        isChanging = false;
        for (const BodyPairContacts* group : hits_) isChanging |= bounce(*group);
        applyEndStopsAndFriction();
    }
}

void StepSolver::forgetImpulsesOfHits() {
    for (const BodyPairContacts* group : hits_) {
        if (touchesHinged_[group->first->bodyA] || touchesHinged_[group->first->bodyB]) continue;
        for (const SolverContact& contact : *group) {
            for (int i = 0; i < contact.rowCount; ++i) {
                ContactRow& row = rows_[contact.firstRow + i];
                if (isHit(row)) row.normalImpulse = row.frictionImpulse1 = row.frictionImpulse2 = 0;
            }
        }
    }
}

void StepSolver::markDueSearches() {
    const double kToleratedArcShareOfAllowedDepth = 0.1;
    for (size_t i = 0; i < bodies_.size(); ++i) {
        const SolverBody& solverBody = solverBodies_[i];
        if (!solverBody.isFree || !solverBody.isNearSomething || solverBody.linkage || bodies_[i].hasUniformInertia) continue;
        const double radiansPerSubstep = length(solverBody.spin) * kSubstepSeconds;
        searches_[i].turnedRadians += radiansPerSubstep;
        const double angleAfterNext = searches_[i].turnedRadians + radiansPerSubstep;
        const double arcHeight = bodies_[i].reach * angleAfterNext * angleAfterNext / 2;
        searches_[i].isDue = arcHeight > kToleratedArcShareOfAllowedDepth * allowedDepth(bodies_[i].smallestSide);
        isSearchDue_ |= searches_[i].isDue;
    }
}

void StepSolver::updateSearches() {
    for (size_t i = 0; i < bodies_.size(); ++i) {
        const SolverBody& solverBody = solverBodies_[i];
        searches_[i].isDue = searches_[i].isDue || solverBody.isSlender;
        searches_[i].maxTravel += length(solverBody.movedSinceSearch) + length(solverBody.turnedSinceSearch) * bodies_[i].reach;
    }
}

void StepSolver::storeVelocities() {
    for (size_t i = 0; i < bodies_.size(); ++i) {
        if (!solverBodies_[i].isFree) continue;
        solverBodies_[i].readVelocity();
        limitSpinAboutLength(solverBodies_[i]);
        bodies_[i].velocity = solverBodies_[i].velocity;
        bodies_[i].spin = solverBodies_[i].spin;
    }
}

void StepSolver::storeContacts() {
    for (const SolverContact& contact : contacts_) {
        World::Contact& stored = world_.contacts_[contact.contactIndex];
        stored.rollingImpulse = contact.rollingImpulse;
        const double nearGap = touchingGap(*world_.pieces_[stored.pieceA].shape, *world_.pieces_[stored.pieceB].shape);
        bool isNear = false;
        for (int k = 0; k < contact.rowCount; ++k) {
            const ContactRow& row = rows_[contact.firstRow + k];
            World::TouchPoint& point = stored.points[k];
            point.gap = contact.gapNow(row, solverBodies_[contact.bodyA], solverBodies_[contact.bodyB]);
            point.normalImpulse = row.normalImpulse;
            point.frictionImpulse = contact.tangent1 * row.frictionImpulse1 + contact.tangent2 * row.frictionImpulse2;
            isNear |= point.gap <= nearGap;
        }
        const bool pressesNow = contact.pressedAfterSeconds >= 0, pressedEarlierInStep = firstSubstep_ > 0 && stored.presses;
        stored.presses = pressesNow || pressedEarlierInStep;
        stored.touches = stored.presses || isNear;
        if (!stored.touches) stored.sinceSeconds = -1;
        if (stored.presses && stored.sinceSeconds < 0) stored.sinceSeconds = world_.seconds() + contact.pressedAfterSeconds;
    }
}

}
