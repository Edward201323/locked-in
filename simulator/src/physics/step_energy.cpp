#include <algorithm>

#include "step_solver.h"

namespace physics {

namespace {

int firstBodyOf(const Linkage& linkage) { return linkage.bodyOf(linkage.firstLinkWithBody()); }

}

void StepSolver::groupByEnergy(const std::vector<const BodyPairContacts*>& pressedGroups, bool includesHinged) {
    for (const EnergyMember& each : members_) memberOfBody_[each.body] = -1;
    members_.clear();
    const auto leaderOf = [&](int member) {
        while (members_[member].leader != member) member = members_[member].leader = members_[members_[member].leader].leader;
        return member;
    };
    const auto memberFor = [&](int body) {
        const SolverBody& solverBody = solverBodies_[body];
        if (!solverBody.isFree || (solverBody.linkage && (!includesHinged || solverBody.linkage->isDriven()))) return -1;
        if (solverBody.linkage) body = firstBodyOf(*solverBody.linkage);
        if (memberOfBody_[body] < 0) {
            memberOfBody_[body] = static_cast<int>(members_.size());
            members_.push_back({body, memberOfBody_[body], solverBody.velocity, solverBody.spin, false});
        }
        return memberOfBody_[body];
    };
    const auto bringsEnergy = [](const SolverBody& solverBody) {
        const bool moves = dot(solverBody.velocity, solverBody.velocity) + dot(solverBody.spin, solverBody.spin) > 0;
        return solverBody.linkage || (!solverBody.isFree && moves);
    };
    for (const BodyPairContacts* const group : pressedGroups) {
        const int memberA = memberFor(group->first->bodyA), memberB = memberFor(group->first->bodyB);
        if (memberA >= 0 && memberB >= 0) {
            const int leaderA = leaderOf(memberA), leaderB = leaderOf(memberB);
            members_[std::max(leaderA, leaderB)].leader = std::min(leaderA, leaderB);
        } else if (memberA >= 0 || memberB >= 0) {
            if (bringsEnergy(memberA >= 0 ? group->b : group->a)) members_[std::max(memberA, memberB)].getsEnergy = true;
        }
    }
    for (size_t i = 0; i < members_.size(); ++i) {
        members_[i].leader = leaderOf(static_cast<int>(i));
        if (members_[i].getsEnergy) members_[members_[i].leader].getsEnergy = true;
    }
}

double StepSolver::twiceSpinEnergy(const Body& body, const Mat3& axes, Vec3 spin, Vec3 other) {
    const Vec3 own = intoAxesOf(axes, spin), ownOther = intoAxesOf(axes, other);
    return body.inertia.x * own.x * ownOther.x + body.inertia.y * own.y * ownOther.y + body.inertia.z * own.z * ownOther.z;
}

double StepSolver::twiceEnergy(const Body& body, const Quat& turn, Vec3 velocity, Vec3 spin) {
    const double linear = body.mass * dot(velocity, velocity);
    return linear + (body.hasUniformInertia ? body.inertia.x * dot(spin, spin) : twiceSpinEnergy(body, mat3Of(turn), spin, spin));
}

template <typename Act>
void StepSolver::forEachMemberOf(size_t leader, const Act& act) {
    for (size_t i = leader; i < members_.size(); ++i) {
        if (members_[i].leader == static_cast<int>(leader)) act(members_[i], bodies_[members_[i].body], solverBodies_[members_[i].body]);
    }
}

template <typename Act>
void StepSolver::forEachBodyOf(size_t leader, const Act& act) {
    forEachMemberOf(leader, [&](const EnergyMember&, const Body& body, SolverBody& solverBody) {
        if (!solverBody.linkage) return act(body, solverBody);
        const Linkage& linkage = *solverBody.linkage;
        for (int link = linkage.firstLinkWithBody(); link < linkage.count(); ++link) {
            SolverBody& each = solverBodies_[linkage.bodyOf(link)];
            each.readVelocity();
            act(bodies_[linkage.bodyOf(link)], each);
        }
    });
}

bool StepSolver::mayAnyGroupGainEnergy() {
    gainedByLeader_.assign(members_.size(), 0);
    for (const EnergyMember& each : members_) {
        if (members_[each.leader].getsEnergy) continue;
        const Body& body = bodies_[each.body];
        const SolverBody& now = solverBodies_[each.body];
        const MotionState& before = motionBefore_[each.body];
        const auto [least, most] = std::minmax({body.inertia.x, body.inertia.y, body.inertia.z});
        gainedByLeader_[each.leader] += body.mass * (dot(now.velocity, now.velocity) - dot(before.velocity, before.velocity)) +
                                        most * dot(now.spin, now.spin) - least * dot(before.spin, before.spin);
    }
    return std::any_of(gainedByLeader_.begin(), gainedByLeader_.end(), [](double gained) { return gained > 0; });
}

void StepSolver::removeEnergyGainedByBounces() {
    if (!mayAnyGroupGainEnergy()) return;
    const double kSurelyNone = -INFINITY;
    for (double& gained : gainedByLeader_) gained = gained > 0 ? 0 : kSurelyNone;
    for (const EnergyMember& each : members_) {
        if (members_[each.leader].getsEnergy || gainedByLeader_[each.leader] == kSurelyNone) continue;
        const Body& body = bodies_[each.body];
        const SolverBody& now = solverBodies_[each.body];
        const MotionState& before = motionBefore_[each.body];
        gainedByLeader_[each.leader] +=
            twiceEnergy(body, body.turn, now.velocity, now.spin) - twiceEnergy(body, before.turn, before.velocity, before.spin);
    }
    for (size_t leader = 0; leader < members_.size(); ++leader) {
        if (gainedByLeader_[leader] > 0) removeEnergyGainedBy(leader);
    }
}

void StepSolver::removeEnergyGainedBy(size_t leader) {
    double allowed = 0, constantTerm = 0, halfLinearTerm = 0, squareTerm = 0;
    forEachMemberOf(leader, [&](const EnergyMember& unbounced, const Body& body, const SolverBody& bounced) {
        const MotionState& before = motionBefore_[unbounced.body];
        const Vec3 velocityChange = bounced.velocity - unbounced.velocity, spinChange = bounced.spin - unbounced.spin;
        const Mat3 axes = mat3Of(body.turn);
        allowed += twiceEnergy(body, before.turn, before.velocity, before.spin);
        constantTerm +=
            body.mass * dot(unbounced.velocity, unbounced.velocity) + twiceSpinEnergy(body, axes, unbounced.spin, unbounced.spin);
        halfLinearTerm += body.mass * dot(unbounced.velocity, velocityChange) + twiceSpinEnergy(body, axes, unbounced.spin, spinChange);
        squareTerm += body.mass * dot(velocityChange, velocityChange) + twiceSpinEnergy(body, axes, spinChange, spinChange);
    });
    const double discriminant = halfLinearTerm * halfLinearTerm - squareTerm * (constantTerm - allowed);
    const double shareOfBounce =
        squareTerm > 0 ? std::clamp((std::sqrt(std::max(discriminant, 0.0)) - halfLinearTerm) / squareTerm, 0.0, 1.0) : 0;

    double mass = 0, twiceLinearEnergy = 0, twiceRotationEnergy = 0;
    Vec3 momentum;
    forEachMemberOf(leader, [&](const EnergyMember& unbounced, const Body& body, SolverBody& bounced) {
        bounced.velocity = unbounced.velocity + (bounced.velocity - unbounced.velocity) * shareOfBounce;
        bounced.spin = unbounced.spin + (bounced.spin - unbounced.spin) * shareOfBounce;
        mass += body.mass;
        momentum = momentum + bounced.velocity * body.mass;
        twiceLinearEnergy += body.mass * dot(bounced.velocity, bounced.velocity);
        twiceRotationEnergy += twiceSpinEnergy(body, mat3Of(body.turn), bounced.spin, bounced.spin);
    });
    const bool wasEnough = discriminant >= 0 && shareOfBounce > 0;
    if (wasEnough) return;

    const Vec3 commonVelocity = momentum * (1 / mass);
    const double twiceCommonEnergy = mass * dot(commonVelocity, commonVelocity);
    const double twiceInnerEnergy = twiceLinearEnergy + twiceRotationEnergy - twiceCommonEnergy;
    const double scale = twiceInnerEnergy > 0 ? std::sqrt(std::clamp((allowed - twiceCommonEnergy) / twiceInnerEnergy, 0.0, 1.0)) : 1;
    forEachMemberOf(leader, [&](const EnergyMember&, const Body&, SolverBody& solverBody) {
        solverBody.velocity = commonVelocity + (solverBody.velocity - commonVelocity) * scale;
        solverBody.spin = solverBody.spin * scale;
    });
}

void StepSolver::removeEnergyGainedOnHinges() {
    pressedGroups_.clear();
    for (const BodyPairContacts& group : groups_) {
        if (isPressing(group)) pressedGroups_.push_back(&group);
    }
    const bool kIncludesHinged = true;
    groupByEnergy(pressedGroups_, kIncludesHinged);
    for (Linkage& linkage : linkages_) {
        const bool isUntouched = !linkage.isDriven() && memberOfBody_[firstBodyOf(linkage)] < 0;
        if (isUntouched && (linkage.energyGained() > 0 || !linkage.isAtEndStop())) linkage.removeEnergy(linkage.energyGained(), false);
    }
    for (size_t i = 0; i < members_.size(); ++i) {
        const bool isLeader = members_[i].leader == static_cast<int>(i);
        if (isLeader && !members_[i].getsEnergy) removeEnergyGainedOnHingesBy(i);
    }
}

void StepSolver::removeEnergyGainedOnHingesBy(size_t leader) {
    double gained = 0;
    bool isAnyFixed = false;
    int memberCount = 0;
    Linkage* lastLinkage = nullptr;
    forEachMemberOf(leader, [&](const EnergyMember& member, const Body& body, const SolverBody& now) {
        ++memberCount;
        if (now.linkage) {
            lastLinkage = now.linkage;
            isAnyFixed |= !now.linkage->isLoose();
            gained += now.linkage->energyGained();
        } else {
            const MotionState& before = motionBefore_[member.body];
            gained += (twiceEnergy(body, body.turn, now.velocity, now.spin) -
                       twiceEnergy(body, before.turn, before.velocity, before.spin)) /
                      2;
        }
    });
    if (!lastLinkage || gained <= 0) return;
    if (memberCount == 1) return lastLinkage->removeEnergy(gained, lastLinkage->isPushedFromOutside());

    double mass = 0;
    Vec3 momentum;
    forEachBodyOf(leader, [&](const Body& body, const SolverBody& solverBody) {
        mass += body.mass;
        momentum = momentum + solverBody.velocity * body.mass;
    });
    const Vec3 commonVelocity = isAnyFixed ? Vec3{} : momentum * (1 / mass);
    double twiceInnerEnergy = 0;
    forEachBodyOf(leader, [&](const Body& body, const SolverBody& solverBody) {
        twiceInnerEnergy += twiceEnergy(body, body.turn, solverBody.velocity - commonVelocity, solverBody.spin);
    });
    const double scale = twiceInnerEnergy > 0 ? std::sqrt(std::max(1 - 2 * gained / twiceInnerEnergy, 0.0)) : 1;
    forEachMemberOf(leader, [&](const EnergyMember&, const Body&, SolverBody& solverBody) {
        if (solverBody.linkage) return solverBody.linkage->scaleSpeeds(scale, commonVelocity);
        solverBody.velocity = commonVelocity + (solverBody.velocity - commonVelocity) * scale;
        solverBody.spin = solverBody.spin * scale;
    });
}

}
