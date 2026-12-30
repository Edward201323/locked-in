#include "linkage.h"

#include <algorithm>

namespace physics {

namespace {

const double kMaxReturnRadiansPerSecond = 1;  // Radians per second, for a hinge that is past its end stop.
const double kMaxReturnMetresPerSecond = 0.2;  // m/s, for a slide.
// kg m2, or kg for a slide. As if a hinge on its path had that on it: no push can be seen in how it turns.
const double kInertiaOfHingeOnPath = 1e6;
const int kFreedomsOfLooseBase = 6;  // Along x, y and z, and then about them.

Vec3 inertiaTimes(const Mat3& turn, Vec3 inertia, Vec3 spin) {
    const Vec3 own = intoAxesOf(turn, spin);
    return turn * Vec3{inertia.x * own.x, inertia.y * own.y, inertia.z * own.z};
}

}

Linkage::Linkage(std::vector<Hinge>& hinges, std::vector<int> awake, const std::optional<TreeBase>& base, Vec3 gravity,
                 double substepSeconds)
    : hinges_(hinges), awake_(std::move(awake)), base_(base), gravity_(gravity), substepSeconds_(substepSeconds) {
    if (base_ && !base_->isHeld) {
        const auto& [velocity, spin] = base_->twist;
        baseFreedoms_ = kFreedomsOfLooseBase;
        speeds_ = {velocity.x, velocity.y, velocity.z, spin.x, spin.y, spin.z};
        angles_.assign(baseFreedoms_, 0);
        for (int freedom = 0; freedom < baseFreedoms_; ++freedom) parentLinks_.push_back(freedom - 1);
    }
    for (int link = baseFreedoms_; link < count(); ++link) {
        const auto found = std::find(awake_.begin(), awake_.end(), hinge(link).parentHinge);
        parentLinks_.push_back(found == awake_.end() ? baseFreedoms_ - 1 : baseFreedoms_ + static_cast<int>(found - awake_.begin()));
        angles_.push_back(hinge(link).angle);
        speeds_.push_back(hinge(link).speed);
        const HingeFriction& friction = hinge(link).friction;
        hasDryFriction_ |= (friction.dry > 0 || friction.perLoad > 0) && !hinge(link).isOnPath;
        hasRailFriction_ |= hasRailFriction(link);
        hasSprings_ |= hinge(link).spring.isThere();
    }
    isLed_ = std::any_of(awake_.begin(), awake_.end(), [&](int each) { return hinges_[each].motor || hinges_[each].isOnPath; });
    isDriven_ = hasSprings_ || isLed_;
    impulsePerLink_.resize(count());
    place(angles_, now_);
    next_ = now_;
}

void Linkage::place(const std::vector<double>& angles, Placement& placement) const {
    const int links = count();
    placement.poses.resize(links);
    placement.axes.resize(links);
    placement.origins.resize(links);
    placement.velocityPerSpeed.assign(links * links, {});
    if (isLoose()) {
        const Vec3 moved{angles[0], angles[1], angles[2]}, turned{angles[3], angles[4], angles[5]};
        const Pose at{base_->pose.position + moved, normalized(turnAlong(turned) * base_->pose.turn)};
        std::fill_n(placement.poses.begin(), baseFreedoms_, at);
        std::fill_n(placement.origins.begin(), baseFreedoms_, at.position);
        placement.axes[3] = {1, 0, 0};
        placement.axes[4] = {0, 1, 0};
        placement.axes[5] = {0, 0, 1};
        for (int link = baseFreedoms_ - 1; link < links; ++link) std::copy_n(&placement.axes[3], 3, &placement.velocityPerSpeed[link * links]);
    }
    for (int link = baseFreedoms_; link < links; ++link) {
        const Hinge& own = hinge(link);
        const Pose at = parentLinks_[link] >= 0 ? placement.poses[parentLinks_[link]] * own.poseInParent
                        : base_           ? base_->pose * own.poseInParent
                                          : own.poseInParent;
        const Vec3 axis = mat3Of(at.turn).z;
        placement.origins[link] = at.position;
        if (own.slides) {
            placement.velocityPerSpeed[link * links + link] = axis;
            placement.poses[link] = at * Pose{{0, 0, angles[link]}, {}} * own.bodyInHinge;
        } else {
            placement.axes[link] = axis;
            placement.poses[link] = at * Pose{{}, turnAlong({0, 0, angles[link]})} * own.bodyInHinge;
        }
        const int firstRotation = isLoose() ? 3 : 0;
        for (int k = link; k >= firstRotation; k = parentLinks_[k]) {
            if (k >= baseFreedoms_ && hinge(k).slides) {
                placement.velocityPerSpeed[link * links + k] = placement.velocityPerSpeed[k * links + k];
            } else {
                placement.velocityPerSpeed[link * links + k] = cross(placement.axes[k], placement.poses[link].position - placement.origins[k]);
            }
        }
    }
}

void Linkage::findInertia(const Placement& placement, Matrix& inertia) const {
    const int links = count();
    inertia.size = links;
    inertia.cells.assign(links * links, 0);
    for (int link = firstLinkWithBody(); link < links; ++link) {
        const Mat3 turn = mat3Of(placement.poses[link].turn);
        for (int i = link; i >= 0; i = parentLinks_[i]) {
            const Vec3 linearPerSpeed = placement.velocityPerSpeed[link * links + i] * massOf(link);
            const Vec3 angularPerSpeed = inertiaTimes(turn, inertiaOf(link), placement.axes[i]);
            for (int k = i; k >= 0; k = parentLinks_[k]) {
                inertia.at(i, k) += dot(linearPerSpeed, placement.velocityPerSpeed[link * links + k]) + dot(angularPerSpeed, placement.axes[k]);
            }
        }
        if (link >= baseFreedoms_ && hinge(link).motor) inertia.at(link, link) += hinge(link).motor->rotorInertia;
    }
    for (int i = 0; i < links; ++i) {
        for (int k = 0; k < i; ++k) inertia.at(k, i) = inertia.at(i, k);  // What hangs on a hinge comes after it.
    }
}

// What the hinges would have to do for all of them to go on turning just as fast: hold the weight and keep the bodies on
// their curved ways.
const std::vector<double>& Linkage::torquesToKeepSpeeds(const Placement& placement, const std::vector<double>& speeds) const {
    const int links = count();
    struct LinkMotion {
        Vec3 angularVelocity, angularAcceleration, linearAcceleration;  // Faster is how the spin changes.
    };
    thread_local std::vector<LinkMotion> all;
    thread_local std::vector<double> torques;
    all.assign(links, {});
    torques.assign(links, 0);
    for (int link = firstLinkWithBody(); link < links; ++link) {
        const Vec3 centre = placement.poses[link].position, point = placement.origins[link];
        const int parentLink = parentLinks_[link];
        const LinkMotion parent = parentLink < 0 ? LinkMotion{} : all[parentLink];
        LinkMotion& current = all[link];
        if (link < baseFreedoms_) {
            current.angularVelocity = {speeds[3], speeds[4], speeds[5]};
        } else {
            if (parentLink >= 0) {
                const Vec3 arm = point - placement.poses[parentLink].position;
                current.linearAcceleration = parent.linearAcceleration + cross(parent.angularAcceleration, arm) + cross(parent.angularVelocity, cross(parent.angularVelocity, arm));
            }
            const Vec3 relativeAngularVelocity = placement.axes[link] * speeds[link], arm = centre - point;
            current.angularVelocity = parent.angularVelocity + relativeAngularVelocity;
            current.angularAcceleration = parent.angularAcceleration + cross(parent.angularVelocity, relativeAngularVelocity);
            current.linearAcceleration = current.linearAcceleration + cross(current.angularAcceleration, arm) + cross(current.angularVelocity, cross(current.angularVelocity, arm));
            if (hinge(link).slides) {
                current.linearAcceleration = current.linearAcceleration + cross(parent.angularVelocity, placement.velocityPerSpeed[link * links + link] * (2 * speeds[link]));
            }
        }

        const Mat3 turn = mat3Of(placement.poses[link].turn);
        const Vec3 inertia = inertiaOf(link), force = (current.linearAcceleration - gravity_) * massOf(link);
        const Vec3 torque = inertiaTimes(turn, inertia, current.angularAcceleration) + cross(current.angularVelocity, inertiaTimes(turn, inertia, current.angularVelocity));
        for (int k = link; k >= 0; k = parentLinks_[k]) {
            torques[k] += dot(placement.velocityPerSpeed[link * links + k], force) + dot(placement.axes[k], torque);
        }
    }
    return torques;
}

const Linkage::Matrix& Linkage::inverseOf(const Matrix& matrix) const {
    const int size = matrix.size;
    thread_local Matrix lowerRoot, inverse;
    thread_local std::vector<double> values;
    lowerRoot = matrix;  // Its lower half times the same mirrored is the matrix.
    for (int column = 0; column < size; ++column) {
        for (int row = column; row < size; ++row) {
            double remainder = matrix.at(row, column);
            for (int k = 0; k < column; ++k) remainder -= lowerRoot.at(row, k) * lowerRoot.at(column, k);
            lowerRoot.at(row, column) = row == column ? std::sqrt(remainder) : remainder / lowerRoot.at(column, column);
        }
    }
    inverse.size = size;
    inverse.cells.resize(size * size);
    values.resize(size);
    for (int column = 0; column < size; ++column) {
        for (int row = 0; row < size; ++row) {
            double remainder = row == column;
            for (int k = 0; k < row; ++k) remainder -= lowerRoot.at(row, k) * values[k];
            values[row] = remainder / lowerRoot.at(row, row);
        }
        for (int row = size - 1; row >= column; --row) {
            double remainder = values[row];
            for (int k = row + 1; k < size; ++k) remainder -= lowerRoot.at(k, row) * values[k];
            values[row] = remainder / lowerRoot.at(row, row);
            inverse.at(row, column) = inverse.at(column, row) = values[row];
        }
    }
    return inverse;
}

const std::vector<double>& Linkage::accelerations(const Placement& placement, const Matrix& inertia,
                                                  const std::vector<double>& speeds) const {
    const Matrix& inverseInertia = inverseOf(inertia);
    const std::vector<double>& torques = torquesToKeepSpeeds(placement, speeds);
    thread_local std::vector<double> found;
    found.assign(count(), 0);
    for (int i = 0; i < count(); ++i) {
        for (int k = 0; k < count(); ++k) found[i] -= inverseInertia.at(i, k) * torques[k];
    }
    return found;
}

void Linkage::begin() {
    const int links = count();
    speedsBefore_ = speeds_;
    anglesBefore_ = angles_;
    hasMoved_ = false;
    if (hasRailFriction_) impulsesOnBodies_.assign(links, {});
    for (int i = baseFreedoms_; hasRailFriction_ && i < links; ++i) {
        // Nothing has moved or been pushed yet, so this is what weighs on them.
        if (hasRailFriction(i) && !hinge(i).railForceNewtons) hinge(i).railForceNewtons = railForceOf(i);
    }
    if (hasInertiaAfterMove_) {
        std::swap(inertia_, inertiaAfterMove_);
    } else {
        findInertia(now_, inertia_);
    }
    hasInertiaAfterMove_ = false;
    if (!isDriven_) energyBefore_ = energyOf(inertia_, now_);
    // What the weight and the turning do is taken from the middle of the part. Else a pendulum would gain energy.
    const std::vector<double>& accelerationsAtStart = accelerations(now_, inertia_, speeds_);
    thread_local std::vector<double> angles, speeds;
    thread_local Matrix halfway;
    angles.resize(links);
    speeds.resize(links);
    for (int i = 0; i < links; ++i) {
        angles[i] = angles_[i] + speeds_[i] * substepSeconds_ / 2;
        speeds[i] = speeds_[i] + accelerationsAtStart[i] * substepSeconds_ / 2;
    }
    place(angles, next_);
    findInertia(next_, halfway);
    const std::vector<double>& accelerationsHalfway = accelerations(next_, halfway, speeds);

    hasSpeedPerImpulse_ = false;
    momentumWithoutImpulses_.assign(links, 0);
    impulses_.assign(links, 0);
    endStopImpulsesBefore_.assign(links, 0);
    outsideImpulsesOnBase_.assign(baseFreedoms_, 0);
    for (int i = 0; i < links; ++i) {
        for (int k = 0; k < links; ++k) momentumWithoutImpulses_[i] += inertia_.at(i, k) * (speeds_[k] + accelerationsHalfway[k] * substepSeconds_);
        if (i < baseFreedoms_) continue;
        impulses_[i] = endStopImpulsesBefore_[i] = hinge(i).endStopImpulse;
    }
    for (int i = baseFreedoms_; hasSprings_ && i < links; ++i) momentumWithoutImpulses_[i] += springTorque(i) * substepSeconds_;
    maxDryFrictionImpulses_.assign(links, 0);
    for (int i = baseFreedoms_; hasDryFriction_ && i < links; ++i) {
        const Hinge& own = hinge(i);
        if (own.isOnPath) continue;
        const double gearLoad = std::fabs(own.motorTorque) + std::fabs(own.motorTorque + own.frictionTorque);
        const double load = own.slides ? own.railForceNewtons.value_or(0) : gearLoad;
        maxDryFrictionImpulses_[i] = (own.friction.dry + own.friction.perLoad * load) * substepSeconds_;
        impulses_[i] += own.dryFrictionImpulse;
    }
    updateSaturatedMotors();
}

double Linkage::springTorque(int link) const {
    const Hinge& own = hinge(link);
    if (!own.spring.isThere()) return 0;
    const double perSpeed = own.friction.perSpeed, criticalDampingSquared = 4 * inertia_.at(link, link) * std::fabs(own.spring.perAngle);
    const double dampingShare = perSpeed * perSpeed < criticalDampingSquared ? perSpeed * perSpeed / criticalDampingSquared : 1;
    const double angleAhead = angles_[link] + speeds_[link] * substepSeconds_ * (1 + dampingShare) / 2;
    return own.spring.torqueAt(std::clamp(angleAhead, own.lowest, own.highest));
}

// The share of its voltage that a motor would give if there was no limit, by where its hinge is at the end of the part.
double Linkage::wantedDrive(int link) const {
    const Hinge& own = hinge(link);
    const double speedError = own.goal.speed - speeds_[link];
    return own.motor->drivePerRadian * (own.goal.angle - anglesBefore_[link] + speedError * substepSeconds_) +
           own.motor->drivePerRadianPerSecond * speedError;
}

bool Linkage::updateSaturatedMotors() {
    const int links = count();
    bool hasChanged = false;
    thread_local std::vector<double> driveImpulses;
    const int kMostRounds = 8;
    for (int round = 0; round < kMostRounds; ++round) {
        driveImpulses.assign(links, 0);
        if (!hasSpeedPerImpulse_) speedPerImpulse_ = inertia_;
        for (int i = baseFreedoms_; i < links; ++i) {
            const Hinge& own = hinge(i);
            if (own.isOnPath) {
                driveImpulses[i] = kInertiaOfHingeOnPath * (own.goal.speed + (own.goal.angle - anglesBefore_[i]) / substepSeconds_);
                if (!hasSpeedPerImpulse_) speedPerImpulse_.at(i, i) += kInertiaOfHingeOnPath;
                continue;
            }
            if (!hasSpeedPerImpulse_ && own.friction.perSpeed > 0) speedPerImpulse_.at(i, i) += own.friction.perSpeed * substepSeconds_;
            if (!own.motor) continue;
            const Motor& motor = *own.motor;
            const double stallImpulse = motor.stallTorque() * substepSeconds_;
            double resistance = motor.torqueLostPerSpeed() * substepSeconds_;
            if (own.saturatedDriveSign) {
                driveImpulses[i] = own.saturatedDriveSign * motor.mostDrive * stallImpulse;
            } else {
                const double perSpeed = motor.drivePerRadian * substepSeconds_ + motor.drivePerRadianPerSecond;
                driveImpulses[i] = stallImpulse * (motor.drivePerRadian * (own.goal.angle - anglesBefore_[i]) + perSpeed * own.goal.speed);
                resistance += stallImpulse * perSpeed;
            }
            if (!hasSpeedPerImpulse_) speedPerImpulse_.at(i, i) += resistance;
        }
        if (!hasSpeedPerImpulse_) speedPerImpulse_ = inverseOf(speedPerImpulse_);
        hasSpeedPerImpulse_ = true;
        for (int i = 0; i < links; ++i) {
            speeds_[i] = 0;
            for (int k = 0; k < links; ++k) speeds_[i] += speedPerImpulse_.at(i, k) * (momentumWithoutImpulses_[k] + driveImpulses[k] + impulses_[k]);
        }
        applyDryFriction();
        if (round + 1 == kMostRounds) break;
        for (int i = baseFreedoms_; i < links; ++i) {
            Hinge& own = hinge(i);
            if (!own.motor || own.isOnPath) continue;
            const double drive = wantedDrive(i);
            const int saturatedSign = drive > own.motor->mostDrive ? 1 : drive < -own.motor->mostDrive ? -1 : 0;
            if (saturatedSign == own.saturatedDriveSign) continue;
            own.saturatedDriveSign = saturatedSign;
            hasSpeedPerImpulse_ = false;
        }
        if (hasSpeedPerImpulse_) break;
        hasChanged = true;
    }
    return hasChanged;
}

void Linkage::push(int link, Vec3 impulse, Vec3 angularImpulse, bool isFromSameTree) {
    const int links = count();
    if (hasRailFriction_) impulsesOnBodies_[link] = impulsesOnBodies_[link] + impulse;
    for (int k = link; k >= 0; k = parentLinks_[k]) {
        const double impulseOnLink = dot(now_.velocityPerSpeed[link * links + k], impulse) + dot(now_.axes[k], angularImpulse);
        impulsePerLink_[k] = impulseOnLink;
        impulses_[k] += impulseOnLink;
        if (k < baseFreedoms_ && !isFromSameTree) outsideImpulsesOnBase_[k] += impulseOnLink;
    }
    addSpeedChangesFromAncestors(link, speeds_);
}

// What `along_` does on this link and on all above it. Most of the time goes here, so four speeds at once are summed up before they
// are written.
void Linkage::addSpeedChangesFromAncestors(int link, std::vector<double>& speeds) const {
    const int links = count();
    double* const to = speeds.data();
    int i = 0;
    for (; i + 4 <= links; i += 4) {
        double sums[]{to[i], to[i + 1], to[i + 2], to[i + 3]};
        for (int k = link; k >= 0; k = parentLinks_[k]) {
            const double* const gains = &speedPerImpulse_.cells[k * links + i];
            const double impulse = impulsePerLink_[k];
            for (int each = 0; each < 4; ++each) sums[each] += gains[each] * impulse;
        }
        std::copy_n(sums, 4, to + i);
    }
    for (; i < links; ++i) {
        for (int k = link; k >= 0; k = parentLinks_[k]) to[i] += speedPerImpulse_.at(k, i) * impulsePerLink_[k];
    }
}

// The gains are the same mirrored, and those of one link lie side by side.
void Linkage::addSpeedChanges(int link, double angularImpulse, std::vector<double>& speeds) const {
    const int links = count();
    const double* const gains = &speedPerImpulse_.cells[link * links];
    double* const to = speeds.data();
    for (int i = 0; i < links; ++i) to[i] += gains[i] * angularImpulse;
}

const std::vector<double>& Linkage::speedChangesFrom(int link, Vec3 impulse, Vec3 angularImpulse) const {
    const int links = count();
    speedChanges_.assign(links, 0);
    for (int k = link; k >= 0; k = parentLinks_[k]) {
        impulsePerLink_[k] = dot(now_.velocityPerSpeed[link * links + k], impulse) + dot(now_.axes[k], angularImpulse);
    }
    addSpeedChangesFromAncestors(link, speedChanges_);
    return speedChanges_;
}

Twist Linkage::twistFor(int link, const std::vector<double>& speeds) const {
    Twist twist;
    for (int k = link; k >= 0; k = parentLinks_[k]) {
        twist.velocity = twist.velocity + now_.velocityPerSpeed[link * count() + k] * speeds[k];
        twist.spin = twist.spin + now_.axes[k] * speeds[k];
    }
    return twist;
}

std::optional<Linkage::EndStop> Linkage::endStopOf(int link) const {
    const Hinge& own = hinge(link);
    const double aboveLowest = angles_[link] - own.lowest, belowHighest = own.highest - angles_[link];
    const double sign = aboveLowest < belowHighest ? 1 : -1, gap = std::min(aboveLowest, belowHighest);
    if (std::isinf(gap) || own.isOnPath) return std::nullopt;
    const double maxReturnSpeed = own.slides ? kMaxReturnMetresPerSecond : kMaxReturnRadiansPerSecond;
    return EndStop{link, sign, gap > 0 ? -gap / substepSeconds_ : hasMoved_ ? 0 : std::min(-gap / substepSeconds_, maxReturnSpeed)};
}

void Linkage::applyEndStops() {
    for (int i = baseFreedoms_; i < count(); ++i) {
        const std::optional<EndStop> stop = endStopOf(i);
        if (!stop) continue;
        const double impulseBefore = endStopImpulseOf(*stop);
        const double added =
            std::max(impulseBefore + (stop->targetSpeed - stop->sign * speeds_[i]) / speedPerImpulse_.at(i, i), 0.0) * stop->sign - hinge(i).endStopImpulse;
        if (added == 0) continue;
        hinge(i).endStopImpulse += added;
        addHingeImpulse(i, added);
    }
}

bool Linkage::hasOnlySlidesAbove(int link) const {
    for (; link >= baseFreedoms_; link = parentLinks_[link]) {
        if (!hinge(link).slides) return false;
    }
    return true;
}

Twist Linkage::twistChangeFrom(int link, const EndStop& by) const {
    speedChanges_.assign(count(), 0);
    addSpeedChanges(by.link, by.sign, speedChanges_);
    return twistFor(link, speedChanges_);
}

void Linkage::addEndStopImpulse(const EndStop& stop, double addedImpulse) {
    hinge(stop.link).endStopImpulse += addedImpulse * stop.sign;
    addHingeImpulse(stop.link, addedImpulse * stop.sign);
}

void Linkage::addHingeImpulse(int link, double angularImpulse) {
    impulses_[link] += angularImpulse;
    addSpeedChanges(link, angularImpulse, speeds_);
}

// Each hinge is stopped by its dry friction, or slowed down by as much as that can. What holds one moves the others, so it goes
// round until all agree. Then what stands still does so to the last digits, and nothing creeps.
void Linkage::applyDryFriction() {
    if (!hasDryFriction_) return;
    const int kMostRounds = 100;
    const double kNegligibleSpeedChange = 1e-12;  // Radians per second.
    bool changes = true;
    for (int round = 0; changes && round < kMostRounds; ++round) {
        changes = false;
        for (int i = baseFreedoms_; i < count(); ++i) {
            Hinge& own = hinge(i);
            const double maxImpulse = maxDryFrictionImpulses_[i];
            if (maxImpulse <= 0) continue;
            const double added = std::clamp(own.dryFrictionImpulse - speeds_[i] / speedPerImpulse_.at(i, i), -maxImpulse, maxImpulse) - own.dryFrictionImpulse;
            if (added == 0) continue;
            changes |= std::fabs(added) * speedPerImpulse_.at(i, i) > kNegligibleSpeedChange;
            own.dryFrictionImpulse += added;
            addHingeImpulse(i, added);
        }
    }
}

// What the rails did to all that hangs on a slide, across its way, by how its momentum changed beyond its weight and the pushes on it.
double Linkage::railForceOf(int slide) const {
    const int links = count();
    const auto velocity = [&](int link, const Placement& places, const std::vector<double>& speeds) {
        Vec3 sum;
        for (int k = link; k >= 0; k = parentLinks_[k]) sum = sum + places.velocityPerSpeed[link * links + k] * speeds[k];
        return sum;
    };
    std::vector<bool> isOnSlide(links);
    Vec3 impulseFromRails;
    for (int link = slide; link < links; ++link) {
        isOnSlide[link] = link == slide || (parentLinks_[link] >= 0 && isOnSlide[parentLinks_[link]]);
        if (!isOnSlide[link]) continue;
        const Vec3 velocityChange = velocity(link, next_, speeds_) - velocity(link, now_, speedsBefore_) - gravity_ * substepSeconds_;
        impulseFromRails = impulseFromRails + velocityChange * massOf(link) - impulsesOnBodies_[link];
    }
    const Vec3 slideDirection = next_.velocityPerSpeed[slide * links + slide];
    return length(impulseFromRails - slideDirection * dot(impulseFromRails, slideDirection)) / substepSeconds_;
}

void Linkage::applyEndStopsAndFriction() {
    applyEndStops();
    applyDryFriction();
}

void Linkage::move(bool isPushed) {
    bool isAtEndStop = false;
    for (int i = baseFreedoms_; i < count(); ++i) isAtEndStop |= hinge(i).endStopImpulse != 0;
    for (int i = 0; i < count(); ++i) {
        // Between the speeds before and after is where it is right for what changes evenly, and what is pushed must not go
        // farther than the push allows.
        const bool usesFinalSpeed = isPushed || isAtEndStop || (i >= baseFreedoms_ && hinge(i).isOnPath);
        angles_[i] += substepSeconds_ * (usesFinalSpeed ? speeds_[i] : (speedsBefore_[i] + speeds_[i]) / 2);
    }
    place(angles_, next_);
    if (isLoose() && !isPushedFromOutside()) moveCentreOfMassFreely();
    hasMoved_ = true;
}

// All bodies of a loose tree together.
Linkage::Momentum Linkage::momentumOf(const Matrix& inertia, const std::vector<double>& speeds) {
    double sums[kFreedomsOfLooseBase]{};
    for (int freedom = 0; freedom < kFreedomsOfLooseBase; ++freedom) {
        for (int k = 0; k < inertia.size; ++k) sums[freedom] += inertia.at(freedom, k) * speeds[k];
    }
    return {{sums[0], sums[1], sums[2]}, {sums[3], sums[4], sums[5]}};
}

// From the centre of the base to the centre of all. How the whole moves when only the base turns says it.
Vec3 Linkage::fromBaseToCentre(const Matrix& inertia) {
    return Vec3{inertia.at(1, 5), inertia.at(2, 3), inertia.at(0, 4)} * (1 / inertia.at(0, 0));
}

// Whatever the motors do, the centre of a tree that nothing else touches goes its fallPath like a stone. Each body went straight on
// for this part, and so all together a hair beside it.
void Linkage::moveCentreOfMassFreely() {
    const auto centreOf = [&](const Placement& placement) {
        Vec3 sum;
        for (int link = firstLinkWithBody(); link < count(); ++link) sum = sum + placement.poses[link].position * massOf(link);
        return sum * (1 / inertia_.at(0, 0));
    };
    const Vec3 velocity = momentumOf(inertia_, speedsBefore_).linear * (1 / inertia_.at(0, 0));
    const Vec3 fallPath = velocity * substepSeconds_ + gravity_ * (substepSeconds_ * substepSeconds_ / 2);
    const Vec3 correction = centreOf(now_) + fallPath - centreOf(next_);
    angles_[0] += correction.x;
    angles_[1] += correction.y;
    angles_[2] += correction.z;
    for (int link = 0; link < count(); ++link) {
        next_.poses[link].position = next_.poses[link].position + correction;
        next_.origins[link] = next_.origins[link] + correction;
    }
}

// Only its weight and what pushes it from outside change the momentum of a loose tree, and only the pushes how it turns about
// its centre. Now that its bodies are elsewhere the same speeds make a hair more or less of both, and two of its bodies that press
// on each other do so a hair apart. As if it was stiff, the whole takes that back.
void Linkage::restoreMomentum() {
    const Vec3 toCentreBefore = fromBaseToCentre(inertia_);
    Momentum wanted = momentumOf(inertia_, speedsBefore_);
    const std::vector<double>& outside = outsideImpulsesOnBase_;
    wanted.linear = wanted.linear + Vec3{outside[0], outside[1], outside[2]};
    wanted.angularAboutBase = wanted.angularAboutBase + Vec3{outside[3], outside[4], outside[5]} - cross(toCentreBefore, wanted.linear);
    wanted.linear = wanted.linear + gravity_ * (inertia_.at(0, 0) * substepSeconds_);
    const Matrix& inertia = inertiaAfterMove_;
    wanted.angularAboutBase = wanted.angularAboutBase + cross(fromBaseToCentre(inertia), wanted.linear);

    const Momentum now = momentumOf(inertia, speeds_);
    addMomentumToWholeTree(inertia, {wanted.linear - now.linear, wanted.angularAboutBase - now.angularAboutBase}, speeds_);
}

void Linkage::addMomentumToWholeTree(const Matrix& inertia, const Momentum& momentum, std::vector<double>& speeds) const {
    const auto& [linear, angular] = momentum;
    const double wanted[kFreedomsOfLooseBase]{linear.x, linear.y, linear.z, angular.x, angular.y, angular.z};
    thread_local Matrix wholeInertia;
    wholeInertia.size = kFreedomsOfLooseBase;
    wholeInertia.cells.resize(kFreedomsOfLooseBase * kFreedomsOfLooseBase);
    for (int i = 0; i < kFreedomsOfLooseBase; ++i) {
        for (int k = 0; k < kFreedomsOfLooseBase; ++k) wholeInertia.at(i, k) = inertia.at(i, k);
    }
    const Matrix& inverse = inverseOf(wholeInertia);
    for (int i = 0; i < kFreedomsOfLooseBase; ++i) {
        for (int k = 0; k < kFreedomsOfLooseBase; ++k) speeds[i] += inverse.at(i, k) * wanted[k];
    }
}

double Linkage::kineticEnergyOf(const Matrix& inertia, const std::vector<double>& speeds) {
    double twiceEnergy = 0;
    for (int i = 0; i < inertia.size; ++i) {
        for (int k = 0; k < inertia.size; ++k) twiceEnergy += speeds[i] * inertia.at(i, k) * speeds[k];
    }
    return twiceEnergy / 2;
}

double Linkage::energyOf(const Matrix& inertia, const Placement& placement) const {
    double sum = kineticEnergyOf(inertia, speeds_);
    for (int link = firstLinkWithBody(); link < count(); ++link) sum -= massOf(link) * dot(gravity_, placement.poses[link].position);
    return sum;
}

double Linkage::energy() const {
    Matrix inertia;
    findInertia(now_, inertia);
    return energyOf(inertia, now_);
}

double Linkage::energyLostInHinges() const {
    double sum = 0;
    for (int i = baseFreedoms_; i < count(); ++i) {
        const Hinge& own = hinge(i);
        sum += (own.friction.perSpeed * substepSeconds_ * speeds_[i] - own.dryFrictionImpulse) * (speedsBefore_[i] + speeds_[i]) / 2;
    }
    return std::max(sum, 0.0);
}

bool Linkage::isPushedFromOutside() const {
    return std::any_of(outsideImpulsesOnBase_.begin(), outsideImpulsesOnBase_.end(), [](double push) { return push != 0; });
}

void Linkage::removeEnergy(double joules, bool mayBrakeWholeTree) {
    const double kMaxSpeedup = 1.01, kMinShareOfWhole = 1e-6;
    if (!hasInertiaAfterMove_) findInertia(now_, inertiaAfterMove_);
    const Matrix& inertia = inertiaAfterMove_;
    thread_local std::vector<double> wholeSpeeds, innerSpeeds, driftSpeeds;
    wholeSpeeds.assign(count(), 0);
    innerSpeeds = speeds_;
    driftSpeeds.assign(count(), 0);
    if (isLoose()) addMomentumToWholeTree(inertia, momentumOf(inertia, speeds_), wholeSpeeds);
    for (int i = 0; i < count(); ++i) innerSpeeds[i] -= wholeSpeeds[i];
    if (isLoose() && !mayBrakeWholeTree) {
        const Vec3 drift = momentumOf(inertia, wholeSpeeds).linear * (1 / inertia.at(0, 0));
        driftSpeeds[0] = drift.x;
        driftSpeeds[1] = drift.y;
        driftSpeeds[2] = drift.z;
        for (int i = 0; i < 3; ++i) wholeSpeeds[i] -= driftSpeeds[i];
    }
    const double innerEnergy = kineticEnergyOf(inertia, innerSpeeds), wholeEnergy = kineticEnergyOf(inertia, wholeSpeeds);
    const double innerScale = innerEnergy > 0 ? std::min(std::sqrt(std::max(1 - joules / innerEnergy, 0.0)), kMaxSpeedup) : 1;
    const double remainingJoules = joules - innerEnergy, minRemaining = mayBrakeWholeTree ? 0 : kMinShareOfWhole * wholeEnergy;
    const double wholeScale = remainingJoules > minRemaining ? std::sqrt(std::max(1 - remainingJoules / wholeEnergy, 0.0)) : 1;
    for (int i = 0; i < count(); ++i) speeds_[i] = driftSpeeds[i] + wholeSpeeds[i] * wholeScale + innerSpeeds[i] * innerScale;
    storeHingeSpeeds();
}

void Linkage::scaleSpeeds(double share, Vec3 commonVelocity) {
    const double common[3]{commonVelocity.x, commonVelocity.y, commonVelocity.z};
    for (int i = 0; i < count(); ++i) speeds_[i] = i < baseFreedoms_ && i < 3 ? common[i] + (speeds_[i] - common[i]) * share : speeds_[i] * share;
    storeHingeSpeeds();
}

void Linkage::storeHingeSpeeds() {
    for (int i = baseFreedoms_; i < count(); ++i) hinge(i).speed = speeds_[i];
}

// A blow is over at once. If the end stops pushed as hard again in the next part, they would throw things.
void Linkage::end(bool wasImpact) {
    isAtEndStop_ = false;
    for (int i = baseFreedoms_; i < count(); ++i) isAtEndStop_ |= hinge(i).endStopImpulse != 0;
    hasInertiaAfterMove_ = isLoose() || !isDriven_;
    if (hasInertiaAfterMove_) findInertia(next_, inertiaAfterMove_);
    if (isLoose()) {
        restoreMomentum();
        base_->pose = next_.poses[baseFreedoms_ - 1];
        std::fill_n(angles_.begin(), baseFreedoms_, 0.0);
    }
    for (int i = baseFreedoms_; i < count(); ++i) {
        Hinge& own = hinge(i);
        own.angle = angles_[i];
        own.speed = speeds_[i];
        if (wasImpact) own.endStopImpulse = endStopImpulsesBefore_[i];
        own.drive = own.motorTorque = 0;
        own.frictionTorque = own.isOnPath ? 0 : own.dryFrictionImpulse / substepSeconds_ - own.friction.perSpeed * speeds_[i];
        if (own.motor && !own.isOnPath) {
            own.drive = std::clamp(wantedDrive(i), -own.motor->mostDrive, own.motor->mostDrive);
            own.motorTorque = own.motor->stallTorque() * own.drive - own.motor->torqueLostPerSpeed() * speeds_[i];
        }
        if (hasRailFriction(i)) own.railForceNewtons = railForceOf(i);
        own.goal.angle += own.goal.speed * substepSeconds_;
    }
    std::swap(now_, next_);
    if (!isDriven_) energyGained_ = energyOf(inertiaAfterMove_, now_) - energyBefore_ + energyLostInHinges();
}

}
