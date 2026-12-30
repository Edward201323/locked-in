#include "linkage.h"

#include <algorithm>

namespace physics {

namespace {

const double kFastestWayBack = 1;  // Radians per second, for a hinge that is past its end stop.
const double kFastestSlideBack = 0.2;  // m/s, for a slide.
// kg m2, or kg for a slide. As if a hinge on its path had that on it: no push can be seen in how it turns.
const double kUnstoppable = 1e6;
const int kWaysOfLoose = 6;  // Along x, y and z, and then about them.

Vec3 inertiaTimes(const Mat3& turn, Vec3 inertia, Vec3 spin) {
    const Vec3 own = intoAxesOf(turn, spin);
    return turn * Vec3{inertia.x * own.x, inertia.y * own.y, inertia.z * own.z};
}

}

Linkage::Linkage(std::vector<Hinge>& hinges, std::vector<int> awake, const std::optional<TreeBase>& base, Vec3 gravity,
                 double partSeconds)
    : hinges_(hinges), awake_(std::move(awake)), base_(base), gravity_(gravity), seconds_(partSeconds) {
    if (base_ && !base_->isHeld) {
        const auto& [velocity, spin] = base_->twist;
        ways_ = kWaysOfLoose;
        speeds_ = {velocity.x, velocity.y, velocity.z, spin.x, spin.y, spin.z};
        angles_.assign(ways_, 0);
        for (int way = 0; way < ways_; ++way) above_.push_back(way - 1);
    }
    for (int link = ways_; link < count(); ++link) {
        const auto found = std::find(awake_.begin(), awake_.end(), hinge(link).above);
        above_.push_back(found == awake_.end() ? ways_ - 1 : ways_ + static_cast<int>(found - awake_.begin()));
        angles_.push_back(hinge(link).angle);
        speeds_.push_back(hinge(link).speed);
        const HingeFriction& friction = hinge(link).friction;
        hasDryFriction_ |= (friction.dry > 0 || friction.perLoad > 0) && !hinge(link).isOnPath;
        hasRails_ |= rubsOnRails(link);
        hasSprings_ |= hinge(link).spring.isThere();
    }
    isLed_ = std::any_of(awake_.begin(), awake_.end(), [&](int each) { return hinges_[each].motor || hinges_[each].isOnPath; });
    isDriven_ = hasSprings_ || isLed_;
    along_.resize(count());
    place(angles_, now_);
    next_ = now_;
}

void Linkage::place(const std::vector<double>& angles, Places& places) const {
    const int links = count();
    places.poses.resize(links);
    places.axes.resize(links);
    places.points.resize(links);
    places.levers.assign(links * links, {});
    if (isLoose()) {
        const Vec3 gone{angles[0], angles[1], angles[2]}, turned{angles[3], angles[4], angles[5]};
        const Pose at{base_->pose.position + gone, normalized(turnAlong(turned) * base_->pose.turn)};
        std::fill_n(places.poses.begin(), ways_, at);
        std::fill_n(places.points.begin(), ways_, at.position);
        places.axes[3] = {1, 0, 0};
        places.axes[4] = {0, 1, 0};
        places.axes[5] = {0, 0, 1};
        for (int link = ways_ - 1; link < links; ++link) std::copy_n(&places.axes[3], 3, &places.levers[link * links]);
    }
    for (int link = ways_; link < links; ++link) {
        const Hinge& own = hinge(link);
        const Pose at = above_[link] >= 0 ? places.poses[above_[link]] * own.inAbove
                        : base_           ? base_->pose * own.inAbove
                                          : own.inAbove;
        const Vec3 along = mat3Of(at.turn).z;
        places.points[link] = at.position;
        if (own.slides) {
            places.levers[link * links + link] = along;
            places.poses[link] = at * Pose{{0, 0, angles[link]}, {}} * own.bodyInside;
        } else {
            places.axes[link] = along;
            places.poses[link] = at * Pose{{}, turnAlong({0, 0, angles[link]})} * own.bodyInside;
        }
        const int firstThatTurns = isLoose() ? 3 : 0;
        for (int k = link; k >= firstThatTurns; k = above_[k]) {
            if (k >= ways_ && hinge(k).slides) {
                places.levers[link * links + k] = places.levers[k * links + k];
            } else {
                places.levers[link * links + k] = cross(places.axes[k], places.poses[link].position - places.points[k]);
            }
        }
    }
}

void Linkage::findInertia(const Places& places, Matrix& inertia) const {
    const int links = count();
    inertia.size = links;
    inertia.cells.assign(links * links, 0);
    for (int link = firstWithBody(); link < links; ++link) {
        const Mat3 turn = mat3Of(places.poses[link].turn);
        for (int i = link; i >= 0; i = above_[i]) {
            const Vec3 momentum = places.levers[link * links + i] * massOf(link);
            const Vec3 turning = inertiaTimes(turn, inertiaOf(link), places.axes[i]);
            for (int k = i; k >= 0; k = above_[k]) {
                inertia.at(i, k) += dot(momentum, places.levers[link * links + k]) + dot(turning, places.axes[k]);
            }
        }
        if (link >= ways_ && hinge(link).motor) inertia.at(link, link) += hinge(link).motor->rotorInertia;
    }
    for (int i = 0; i < links; ++i) {
        for (int k = 0; k < i; ++k) inertia.at(k, i) = inertia.at(i, k);  // What hangs on a hinge comes after it.
    }
}

// What the hinges would have to do for all of them to go on turning just as fast: hold the weight and keep the bodies on
// their curved ways.
const std::vector<double>& Linkage::torquesAgainst(const Places& places, const std::vector<double>& speeds) const {
    const int links = count();
    struct Going {
        Vec3 spin, faster, accelerated;  // Faster is how the spin changes.
    };
    thread_local std::vector<Going> all;
    thread_local std::vector<double> torques;
    all.assign(links, {});
    torques.assign(links, 0);
    for (int link = firstWithBody(); link < links; ++link) {
        const Vec3 centre = places.poses[link].position, point = places.points[link];
        const int above = above_[link];
        const Going from = above < 0 ? Going{} : all[above];
        Going& going = all[link];
        if (link < ways_) {
            going.spin = {speeds[3], speeds[4], speeds[5]};
        } else {
            if (above >= 0) {
                const Vec3 arm = point - places.poses[above].position;
                going.accelerated = from.accelerated + cross(from.faster, arm) + cross(from.spin, cross(from.spin, arm));
            }
            const Vec3 turning = places.axes[link] * speeds[link], arm = centre - point;
            going.spin = from.spin + turning;
            going.faster = from.faster + cross(from.spin, turning);
            going.accelerated = going.accelerated + cross(going.faster, arm) + cross(going.spin, cross(going.spin, arm));
            if (hinge(link).slides) {
                going.accelerated = going.accelerated + cross(from.spin, places.levers[link * links + link] * (2 * speeds[link]));
            }
        }

        const Mat3 turn = mat3Of(places.poses[link].turn);
        const Vec3 inertia = inertiaOf(link), force = (going.accelerated - gravity_) * massOf(link);
        const Vec3 torque = inertiaTimes(turn, inertia, going.faster) + cross(going.spin, inertiaTimes(turn, inertia, going.spin));
        for (int k = link; k >= 0; k = above_[k]) {
            torques[k] += dot(places.levers[link * links + k], force) + dot(places.axes[k], torque);
        }
    }
    return torques;
}

const Linkage::Matrix& Linkage::inverseOf(const Matrix& matrix) const {
    const int size = matrix.size;
    thread_local Matrix root, inverse;
    thread_local std::vector<double> values;
    root = matrix;  // Its lower half times the same mirrored is the matrix.
    for (int column = 0; column < size; ++column) {
        for (int row = column; row < size; ++row) {
            double left = matrix.at(row, column);
            for (int k = 0; k < column; ++k) left -= root.at(row, k) * root.at(column, k);
            root.at(row, column) = row == column ? std::sqrt(left) : left / root.at(column, column);
        }
    }
    inverse.size = size;
    inverse.cells.resize(size * size);
    values.resize(size);
    for (int column = 0; column < size; ++column) {
        for (int row = 0; row < size; ++row) {
            double left = row == column;
            for (int k = 0; k < row; ++k) left -= root.at(row, k) * values[k];
            values[row] = left / root.at(row, row);
        }
        for (int row = size - 1; row >= column; --row) {
            double left = values[row];
            for (int k = row + 1; k < size; ++k) left -= root.at(k, row) * values[k];
            values[row] = left / root.at(row, row);
            inverse.at(row, column) = inverse.at(column, row) = values[row];
        }
    }
    return inverse;
}

const std::vector<double>& Linkage::accelerations(const Places& places, const Matrix& inertia,
                                                  const std::vector<double>& speeds) const {
    const Matrix& gains = inverseOf(inertia);
    const std::vector<double>& torques = torquesAgainst(places, speeds);
    thread_local std::vector<double> found;
    found.assign(count(), 0);
    for (int i = 0; i < count(); ++i) {
        for (int k = 0; k < count(); ++k) found[i] -= gains.at(i, k) * torques[k];
    }
    return found;
}

void Linkage::begin() {
    const int links = count();
    speedsBefore_ = speeds_;
    anglesBefore_ = angles_;
    hasMoved_ = false;
    if (hasRails_) pushedBodies_.assign(links, {});
    for (int i = ways_; hasRails_ && i < links; ++i) {
        // Nothing has moved or been pushed yet, so this is what weighs on them.
        if (rubsOnRails(i) && !hinge(i).onRails) hinge(i).onRails = forceOnRails(i);
    }
    if (knowsInertiaThere_) {
        std::swap(inertia_, inertiaThere_);
    } else {
        findInertia(now_, inertia_);
    }
    knowsInertiaThere_ = false;
    if (!isDriven_) energyBefore_ = energyOf(inertia_, now_);
    // What the weight and the turning do is taken from the middle of the part. Else a pendulum would gain energy.
    const std::vector<double>& first = accelerations(now_, inertia_, speeds_);
    thread_local std::vector<double> angles, speeds;
    thread_local Matrix halfway;
    angles.resize(links);
    speeds.resize(links);
    for (int i = 0; i < links; ++i) {
        angles[i] = angles_[i] + speeds_[i] * seconds_ / 2;
        speeds[i] = speeds_[i] + first[i] * seconds_ / 2;
    }
    place(angles, next_);
    findInertia(next_, halfway);
    const std::vector<double>& middle = accelerations(next_, halfway, speeds);

    hasGains_ = false;
    momentum_.assign(links, 0);
    pushed_.assign(links, 0);
    stoppedBefore_.assign(links, 0);
    pushedFromOutside_.assign(ways_, 0);
    for (int i = 0; i < links; ++i) {
        for (int k = 0; k < links; ++k) momentum_[i] += inertia_.at(i, k) * (speeds_[k] + middle[k] * seconds_);
        if (i < ways_) continue;
        pushed_[i] = stoppedBefore_[i] = hinge(i).stopped;
    }
    for (int i = ways_; hasSprings_ && i < links; ++i) momentum_[i] += springTorque(i) * seconds_;
    mostRubbed_.assign(links, 0);
    for (int i = ways_; hasDryFriction_ && i < links; ++i) {
        const Hinge& own = hinge(i);
        if (own.isOnPath) continue;
        const double onGears = std::fabs(own.motorTorque) + std::fabs(own.motorTorque + own.frictionTorque);
        const double borne = own.slides ? own.onRails.value_or(0) : onGears;
        mostRubbed_[i] = (own.friction.dry + own.friction.perLoad * borne) * seconds_;
        pushed_[i] += own.rubbed;
    }
    settle();
}

double Linkage::springTorque(int link) const {
    const Hinge& own = hinge(link);
    if (!own.spring.isThere()) return 0;
    const double perSpeed = own.friction.perSpeed, swings = 4 * inertia_.at(link, link) * std::fabs(own.spring.perAngle);
    const double damped = perSpeed * perSpeed < swings ? perSpeed * perSpeed / swings : 1;
    const double ahead = angles_[link] + speeds_[link] * seconds_ * (1 + damped) / 2;
    return own.spring.torqueAt(std::clamp(ahead, own.lowest, own.highest));
}

// The share of its voltage that a motor would give if there was no limit, by where its hinge is at the end of the part.
double Linkage::wantedDrive(int link) const {
    const Hinge& own = hinge(link);
    const double faster = own.goal.speed - speeds_[link];
    return own.motor->drivePerRadian * (own.goal.angle - anglesBefore_[link] + faster * seconds_) +
           own.motor->drivePerRadianPerSecond * faster;
}

bool Linkage::settle() {
    const int links = count();
    bool isOther = false;
    thread_local std::vector<double> driven;
    const int kMostRounds = 8;
    for (int round = 0; round < kMostRounds; ++round) {
        driven.assign(links, 0);
        if (!hasGains_) gains_ = inertia_;
        for (int i = ways_; i < links; ++i) {
            const Hinge& own = hinge(i);
            if (own.isOnPath) {
                driven[i] = kUnstoppable * (own.goal.speed + (own.goal.angle - anglesBefore_[i]) / seconds_);
                if (!hasGains_) gains_.at(i, i) += kUnstoppable;
                continue;
            }
            if (!hasGains_ && own.friction.perSpeed > 0) gains_.at(i, i) += own.friction.perSpeed * seconds_;
            if (!own.motor) continue;
            const Motor& motor = *own.motor;
            const double most = motor.stallTorque() * seconds_;
            double against = motor.torqueLostPerSpeed() * seconds_;
            if (own.atMostDrive) {
                driven[i] = own.atMostDrive * motor.mostDrive * most;
            } else {
                const double perSpeed = motor.drivePerRadian * seconds_ + motor.drivePerRadianPerSecond;
                driven[i] = most * (motor.drivePerRadian * (own.goal.angle - anglesBefore_[i]) + perSpeed * own.goal.speed);
                against += most * perSpeed;
            }
            if (!hasGains_) gains_.at(i, i) += against;
        }
        if (!hasGains_) gains_ = inverseOf(gains_);
        hasGains_ = true;
        for (int i = 0; i < links; ++i) {
            speeds_[i] = 0;
            for (int k = 0; k < links; ++k) speeds_[i] += gains_.at(i, k) * (momentum_[k] + driven[k] + pushed_[k]);
        }
        rub();
        if (round + 1 == kMostRounds) break;
        for (int i = ways_; i < links; ++i) {
            Hinge& own = hinge(i);
            if (!own.motor || own.isOnPath) continue;
            const double wanted = wantedDrive(i);
            const int atMost = wanted > own.motor->mostDrive ? 1 : wanted < -own.motor->mostDrive ? -1 : 0;
            if (atMost == own.atMostDrive) continue;
            own.atMostDrive = atMost;
            hasGains_ = false;
        }
        if (hasGains_) break;
        isOther = true;
    }
    return isOther;
}

void Linkage::push(int link, Vec3 newtonSeconds, Vec3 turning, bool isFromInside) {
    const int links = count();
    if (hasRails_) pushedBodies_[link] = pushedBodies_[link] + newtonSeconds;
    for (int k = link; k >= 0; k = above_[k]) {
        const double along = dot(now_.levers[link * links + k], newtonSeconds) + dot(now_.axes[k], turning);
        along_[k] = along;
        pushed_[k] += along;
        if (k < ways_ && !isFromInside) pushedFromOutside_[k] += along;
    }
    addGainsUpFrom(link, speeds_);
}

// What `along_` does on this link and on all above it. Most of the time goes here, so four speeds at once are summed up before they
// are written.
void Linkage::addGainsUpFrom(int link, std::vector<double>& speeds) const {
    const int links = count();
    double* const to = speeds.data();
    int i = 0;
    for (; i + 4 <= links; i += 4) {
        double sums[]{to[i], to[i + 1], to[i + 2], to[i + 3]};
        for (int k = link; k >= 0; k = above_[k]) {
            const double* const gains = &gains_.cells[k * links + i];
            const double along = along_[k];
            for (int each = 0; each < 4; ++each) sums[each] += gains[each] * along;
        }
        std::copy_n(sums, 4, to + i);
    }
    for (; i < links; ++i) {
        for (int k = link; k >= 0; k = above_[k]) to[i] += gains_.at(k, i) * along_[k];
    }
}

// The gains are the same mirrored, and those of one link lie side by side.
void Linkage::addGains(int link, double newtonMetreSeconds, std::vector<double>& speeds) const {
    const int links = count();
    const double* const gains = &gains_.cells[link * links];
    double* const to = speeds.data();
    for (int i = 0; i < links; ++i) to[i] += gains[i] * newtonMetreSeconds;
}

const std::vector<double>& Linkage::speedsGained(int link, Vec3 newtonSeconds, Vec3 turning) const {
    const int links = count();
    gained_.assign(links, 0);
    for (int k = link; k >= 0; k = above_[k]) {
        along_[k] = dot(now_.levers[link * links + k], newtonSeconds) + dot(now_.axes[k], turning);
    }
    addGainsUpFrom(link, gained_);
    return gained_;
}

Twist Linkage::twistFor(int link, const std::vector<double>& speeds) const {
    Twist twist;
    for (int k = link; k >= 0; k = above_[k]) {
        twist.velocity = twist.velocity + now_.levers[link * count() + k] * speeds[k];
        twist.spin = twist.spin + now_.axes[k] * speeds[k];
    }
    return twist;
}

std::optional<Linkage::EndStop> Linkage::endStopOf(int link) const {
    const Hinge& own = hinge(link);
    const double aboveLowest = angles_[link] - own.lowest, belowHighest = own.highest - angles_[link];
    const double sign = aboveLowest < belowHighest ? 1 : -1, gap = std::min(aboveLowest, belowHighest);
    if (std::isinf(gap) || own.isOnPath) return std::nullopt;
    const double fastestBack = own.slides ? kFastestSlideBack : kFastestWayBack;
    return EndStop{link, sign, gap > 0 ? -gap / seconds_ : hasMoved_ ? 0 : std::min(-gap / seconds_, fastestBack)};
}

void Linkage::stopAtEnds() {
    for (int i = ways_; i < count(); ++i) {
        const std::optional<EndStop> stop = endStopOf(i);
        if (!stop) continue;
        const double before = stoppedAt(*stop);
        const double added =
            std::max(before + (stop->wanted - stop->sign * speeds_[i]) / gains_.at(i, i), 0.0) * stop->sign - hinge(i).stopped;
        if (added == 0) continue;
        hinge(i).stopped += added;
        addAt(i, added);
    }
}

bool Linkage::goesStraight(int link) const {
    for (; link >= ways_; link = above_[link]) {
        if (!hinge(link).slides) return false;
    }
    return true;
}

Twist Linkage::twistGained(int link, const EndStop& by) const {
    gained_.assign(count(), 0);
    addGains(by.link, by.sign, gained_);
    return twistFor(link, gained_);
}

void Linkage::pushAtEnd(const EndStop& stop, double added) {
    hinge(stop.link).stopped += added * stop.sign;
    addAt(stop.link, added * stop.sign);
}

void Linkage::addAt(int link, double newtonMetreSeconds) {
    pushed_[link] += newtonMetreSeconds;
    addGains(link, newtonMetreSeconds, speeds_);
}

// Each hinge is stopped by its dry friction, or slowed down by as much as that can. What holds one moves the others, so it goes
// round until all agree. Then what stands still does so to the last digits, and nothing creeps.
void Linkage::rub() {
    if (!hasDryFriction_) return;
    const int kMostRounds = 100;
    const double kStill = 1e-12;  // Radians per second.
    bool changes = true;
    for (int round = 0; changes && round < kMostRounds; ++round) {
        changes = false;
        for (int i = ways_; i < count(); ++i) {
            Hinge& own = hinge(i);
            const double most = mostRubbed_[i];
            if (most <= 0) continue;
            const double added = std::clamp(own.rubbed - speeds_[i] / gains_.at(i, i), -most, most) - own.rubbed;
            if (added == 0) continue;
            changes |= std::fabs(added) * gains_.at(i, i) > kStill;
            own.rubbed += added;
            addAt(i, added);
        }
    }
}

// What the rails did to all that hangs on a slide, across its way, by how its momentum changed beyond its weight and the pushes on it.
double Linkage::forceOnRails(int slide) const {
    const int links = count();
    const auto velocity = [&](int link, const Places& places, const std::vector<double>& speeds) {
        Vec3 sum;
        for (int k = link; k >= 0; k = above_[k]) sum = sum + places.levers[link * links + k] * speeds[k];
        return sum;
    };
    std::vector<bool> hangs(links);
    Vec3 given;
    for (int link = slide; link < links; ++link) {
        hangs[link] = link == slide || (above_[link] >= 0 && hangs[above_[link]]);
        if (!hangs[link]) continue;
        const Vec3 faster = velocity(link, next_, speeds_) - velocity(link, now_, speedsBefore_) - gravity_ * seconds_;
        given = given + faster * massOf(link) - pushedBodies_[link];
    }
    const Vec3 along = next_.levers[slide * links + slide];
    return length(given - along * dot(given, along)) / seconds_;
}

void Linkage::resist() {
    stopAtEnds();
    rub();
}

void Linkage::move(bool isPushed) {
    bool isStopped = false;
    for (int i = ways_; i < count(); ++i) isStopped |= hinge(i).stopped != 0;
    for (int i = 0; i < count(); ++i) {
        // Between the speeds before and after is where it is right for what changes evenly, and what is pushed must not go
        // farther than the push allows.
        const bool isAsAtItsEnd = isPushed || isStopped || (i >= ways_ && hinge(i).isOnPath);
        angles_[i] += seconds_ * (isAsAtItsEnd ? speeds_[i] : (speedsBefore_[i] + speeds_[i]) / 2);
    }
    place(angles_, next_);
    if (isLoose() && !isPushedFromOutside()) flyFreely();
    hasMoved_ = true;
}

// All bodies of a loose tree together.
Linkage::Momentum Linkage::momentumOf(const Matrix& inertia, const std::vector<double>& speeds) {
    double sums[kWaysOfLoose]{};
    for (int way = 0; way < kWaysOfLoose; ++way) {
        for (int k = 0; k < inertia.size; ++k) sums[way] += inertia.at(way, k) * speeds[k];
    }
    return {{sums[0], sums[1], sums[2]}, {sums[3], sums[4], sums[5]}};
}

// From the centre of the base to the centre of all. How the whole moves when only the base turns says it.
Vec3 Linkage::fromBaseToCentre(const Matrix& inertia) {
    return Vec3{inertia.at(1, 5), inertia.at(2, 3), inertia.at(0, 4)} * (1 / inertia.at(0, 0));
}

// Whatever the motors do, the centre of a tree that nothing else touches goes its way like a stone. Each body went straight on
// for this part, and so all together a hair beside it.
void Linkage::flyFreely() {
    const auto centreOf = [&](const Places& places) {
        Vec3 sum;
        for (int link = firstWithBody(); link < count(); ++link) sum = sum + places.poses[link].position * massOf(link);
        return sum * (1 / inertia_.at(0, 0));
    };
    const Vec3 velocity = momentumOf(inertia_, speedsBefore_).along * (1 / inertia_.at(0, 0));
    const Vec3 way = velocity * seconds_ + gravity_ * (seconds_ * seconds_ / 2);
    const Vec3 missing = centreOf(now_) + way - centreOf(next_);
    angles_[0] += missing.x;
    angles_[1] += missing.y;
    angles_[2] += missing.z;
    for (int link = 0; link < count(); ++link) {
        next_.poses[link].position = next_.poses[link].position + missing;
        next_.points[link] = next_.points[link] + missing;
    }
}

// Only its weight and what pushes it from outside change the momentum of a loose tree, and only the pushes how it turns about
// its centre. Now that its bodies are elsewhere the same speeds make a hair more or less of both, and two of its bodies that press
// on each other do so a hair apart. As if it was stiff, the whole takes that back.
void Linkage::keepMomentum() {
    const Vec3 toCentreBefore = fromBaseToCentre(inertia_);
    Momentum wanted = momentumOf(inertia_, speedsBefore_);
    const std::vector<double>& pushed = pushedFromOutside_;
    wanted.along = wanted.along + Vec3{pushed[0], pushed[1], pushed[2]};
    wanted.turning = wanted.turning + Vec3{pushed[3], pushed[4], pushed[5]} - cross(toCentreBefore, wanted.along);
    wanted.along = wanted.along + gravity_ * (inertia_.at(0, 0) * seconds_);
    const Matrix& inertia = inertiaThere_;
    wanted.turning = wanted.turning + cross(fromBaseToCentre(inertia), wanted.along);

    const Momentum now = momentumOf(inertia, speeds_);
    addAsOne(inertia, {wanted.along - now.along, wanted.turning - now.turning}, speeds_);
}

void Linkage::addAsOne(const Matrix& inertia, const Momentum& momentum, std::vector<double>& speeds) const {
    const auto& [along, turning] = momentum;
    const double missing[kWaysOfLoose]{along.x, along.y, along.z, turning.x, turning.y, turning.z};
    thread_local Matrix whole;
    whole.size = kWaysOfLoose;
    whole.cells.resize(kWaysOfLoose * kWaysOfLoose);
    for (int i = 0; i < kWaysOfLoose; ++i) {
        for (int k = 0; k < kWaysOfLoose; ++k) whole.at(i, k) = inertia.at(i, k);
    }
    const Matrix& inverse = inverseOf(whole);
    for (int i = 0; i < kWaysOfLoose; ++i) {
        for (int k = 0; k < kWaysOfLoose; ++k) speeds[i] += inverse.at(i, k) * missing[k];
    }
}

double Linkage::movingOf(const Matrix& inertia, const std::vector<double>& speeds) {
    double twice = 0;
    for (int i = 0; i < inertia.size; ++i) {
        for (int k = 0; k < inertia.size; ++k) twice += speeds[i] * inertia.at(i, k) * speeds[k];
    }
    return twice / 2;
}

double Linkage::energyOf(const Matrix& inertia, const Places& places) const {
    double sum = movingOf(inertia, speeds_);
    for (int link = firstWithBody(); link < count(); ++link) sum -= massOf(link) * dot(gravity_, places.poses[link].position);
    return sum;
}

double Linkage::energy() const {
    Matrix inertia;
    findInertia(now_, inertia);
    return energyOf(inertia, now_);
}

double Linkage::lostInHinges() const {
    double sum = 0;
    for (int i = ways_; i < count(); ++i) {
        const Hinge& own = hinge(i);
        sum += (own.friction.perSpeed * seconds_ * speeds_[i] - own.rubbed) * (speedsBefore_[i] + speeds_[i]) / 2;
    }
    return std::max(sum, 0.0);
}

bool Linkage::isPushedFromOutside() const {
    return std::any_of(pushedFromOutside_.begin(), pushedFromOutside_.end(), [](double push) { return push != 0; });
}

void Linkage::takeBack(double joules, bool alsoFromWhole) {
    const double kMostFaster = 1.01, kLeast = 1e-6;
    if (!knowsInertiaThere_) findInertia(now_, inertiaThere_);
    const Matrix& inertia = inertiaThere_;
    thread_local std::vector<double> asOne, within, onward;
    asOne.assign(count(), 0);
    within = speeds_;
    onward.assign(count(), 0);
    if (isLoose()) addAsOne(inertia, momentumOf(inertia, speeds_), asOne);
    for (int i = 0; i < count(); ++i) within[i] -= asOne[i];
    if (isLoose() && !alsoFromWhole) {
        const Vec3 along = momentumOf(inertia, asOne).along * (1 / inertia.at(0, 0));
        onward[0] = along.x;
        onward[1] = along.y;
        onward[2] = along.z;
        for (int i = 0; i < 3; ++i) asOne[i] -= onward[i];
    }
    const double inside = movingOf(inertia, within), whole = movingOf(inertia, asOne);
    const double share = inside > 0 ? std::min(std::sqrt(std::max(1 - joules / inside, 0.0)), kMostFaster) : 1;
    const double left = joules - inside, least = alsoFromWhole ? 0 : kLeast * whole;
    const double kept = left > least ? std::sqrt(std::max(1 - left / whole, 0.0)) : 1;
    for (int i = 0; i < count(); ++i) speeds_[i] = onward[i] + asOne[i] * kept + within[i] * share;
    turnHinges();
}

void Linkage::slowDown(double share, Vec3 together) {
    const double along[3]{together.x, together.y, together.z};
    for (int i = 0; i < count(); ++i) speeds_[i] = i < ways_ && i < 3 ? along[i] + (speeds_[i] - along[i]) * share : speeds_[i] * share;
    turnHinges();
}

void Linkage::turnHinges() {
    for (int i = ways_; i < count(); ++i) hinge(i).speed = speeds_[i];
}

// A blow is over at once. If the end stops pushed as hard again in the next part, they would throw things.
void Linkage::end(bool wasBlow) {
    isStopped_ = false;
    for (int i = ways_; i < count(); ++i) isStopped_ |= hinge(i).stopped != 0;
    knowsInertiaThere_ = isLoose() || !isDriven_;
    if (knowsInertiaThere_) findInertia(next_, inertiaThere_);
    if (isLoose()) {
        keepMomentum();
        base_->pose = next_.poses[ways_ - 1];
        std::fill_n(angles_.begin(), ways_, 0.0);
    }
    for (int i = ways_; i < count(); ++i) {
        Hinge& own = hinge(i);
        own.angle = angles_[i];
        own.speed = speeds_[i];
        if (wasBlow) own.stopped = stoppedBefore_[i];
        own.drive = own.motorTorque = 0;
        own.frictionTorque = own.isOnPath ? 0 : own.rubbed / seconds_ - own.friction.perSpeed * speeds_[i];
        if (own.motor && !own.isOnPath) {
            own.drive = std::clamp(wantedDrive(i), -own.motor->mostDrive, own.motor->mostDrive);
            own.motorTorque = own.motor->stallTorque() * own.drive - own.motor->torqueLostPerSpeed() * speeds_[i];
        }
        if (rubsOnRails(i)) own.onRails = forceOnRails(i);
        own.goal.angle += own.goal.speed * seconds_;
    }
    std::swap(now_, next_);
    if (!isDriven_) energyGained_ = energyOf(inertiaThere_, now_) - energyBefore_ + lostInHinges();
}

}
