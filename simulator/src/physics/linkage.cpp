#include "linkage.h"

#include <algorithm>

namespace physics {

namespace {

const double kFastestWayBack = 1;  // Radians per second, for a hinge that is past its end stop.
// kg m2. As if a hinge on its path had that on it: no push can be seen in how it turns.
const double kUnstoppable = 1e6;

Vec3 inertiaTimes(const Mat3& turn, Vec3 inertia, Vec3 spin) {
    const Vec3 own = intoAxesOf(turn, spin);
    return turn * Vec3{inertia.x * own.x, inertia.y * own.y, inertia.z * own.z};
}

}

Linkage::Linkage(std::vector<Hinge>& hinges, std::vector<int> awake, Vec3 gravity, double partSeconds)
    : hinges_(hinges), awake_(std::move(awake)), gravity_(gravity), seconds_(partSeconds) {
    for (int link = 0; link < count(); ++link) {
        const auto found = std::find(awake_.begin(), awake_.end(), hinge(link).above);
        above_.push_back(found == awake_.end() ? -1 : static_cast<int>(found - awake_.begin()));
        angles_.push_back(hinge(link).angle);
        speeds_.push_back(hinge(link).speed);
    }
    place(angles_, now_);
    next_ = now_;
}

void Linkage::place(const std::vector<double>& angles, Places& places) const {
    const int links = count();
    places.poses.resize(links), places.axes.resize(links), places.points.resize(links);
    places.levers.assign(links * links, {});
    for (int link = 0; link < links; ++link) {
        const Hinge& own = hinge(link);
        const Pose at = above_[link] < 0 ? own.inAbove : places.poses[above_[link]] * own.inAbove;
        places.axes[link] = mat3Of(at.turn).z;
        places.points[link] = at.position;
        places.poses[link] = at * Pose{{}, turnAlong({0, 0, angles[link]})} * own.bodyInside;
        for (int k = link; k >= 0; k = above_[k]) {
            places.levers[link * links + k] = cross(places.axes[k], places.poses[link].position - places.points[k]);
        }
    }
}

Linkage::Matrix Linkage::inertiaAt(const Places& places) const {
    const int links = count();
    Matrix inertia{links, std::vector<double>(links * links)};
    for (int link = 0; link < links; ++link) {
        const Mat3 turn = mat3Of(places.poses[link].turn);
        for (int i = link; i >= 0; i = above_[i]) {
            const Vec3 momentum = places.levers[link * links + i] * hinge(link).mass;
            const Vec3 turning = inertiaTimes(turn, hinge(link).inertia, places.axes[i]);
            for (int k = i; k >= 0; k = above_[k]) {
                inertia.at(i, k) += dot(momentum, places.levers[link * links + k]) + dot(turning, places.axes[k]);
            }
        }
        if (hinge(link).motor) inertia.at(link, link) += hinge(link).motor->rotorInertia;
    }
    for (int i = 0; i < links; ++i) {
        for (int k = 0; k < i; ++k) inertia.at(k, i) = inertia.at(i, k);  // What hangs on a hinge comes after it.
    }
    return inertia;
}

// What the hinges would have to do for all of them to go on turning just as fast: hold the weight and keep the bodies on
// their curved ways.
std::vector<double> Linkage::torquesAgainst(const Places& places, const std::vector<double>& speeds) const {
    const int links = count();
    struct Going {
        Vec3 spin, faster, accelerated;  // Faster is how the spin changes.
    };
    std::vector<Going> all(links);
    std::vector<double> torques(links);
    for (int link = 0; link < links; ++link) {
        const Vec3 centre = places.poses[link].position, point = places.points[link];
        const int above = above_[link];
        const Going from = above < 0 ? Going{} : all[above];
        Going& going = all[link];
        if (above >= 0) {
            const Vec3 arm = point - places.poses[above].position;
            going.accelerated = from.accelerated + cross(from.faster, arm) + cross(from.spin, cross(from.spin, arm));
        }
        const Vec3 turning = places.axes[link] * speeds[link], arm = centre - point;
        going.spin = from.spin + turning;
        going.faster = from.faster + cross(from.spin, turning);
        going.accelerated = going.accelerated + cross(going.faster, arm) + cross(going.spin, cross(going.spin, arm));

        const Hinge& own = hinge(link);
        const Mat3 turn = mat3Of(places.poses[link].turn);
        const Vec3 force = (going.accelerated - gravity_) * own.mass;
        const Vec3 torque = inertiaTimes(turn, own.inertia, going.faster) +
                            cross(going.spin, inertiaTimes(turn, own.inertia, going.spin));
        for (int k = link; k >= 0; k = above_[k]) {
            torques[k] += dot(places.levers[link * links + k], force) + dot(places.axes[k], torque);
        }
    }
    return torques;
}

Linkage::Matrix Linkage::inverseOf(const Matrix& matrix) const {
    const int size = matrix.size;
    Matrix root = matrix;  // Its lower half times the same mirrored is the matrix.
    for (int column = 0; column < size; ++column) {
        for (int row = column; row < size; ++row) {
            double left = matrix.at(row, column);
            for (int k = 0; k < column; ++k) left -= root.at(row, k) * root.at(column, k);
            root.at(row, column) = row == column ? std::sqrt(left) : left / root.at(column, column);
        }
    }
    Matrix inverse{size, std::vector<double>(size * size)};
    std::vector<double> values(size);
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

std::vector<double> Linkage::accelerations(const Places& places, const std::vector<double>& speeds) const {
    const Matrix gains = inverseOf(inertiaAt(places));
    const std::vector<double> torques = torquesAgainst(places, speeds);
    std::vector<double> found(count());
    for (int i = 0; i < count(); ++i) {
        for (int k = 0; k < count(); ++k) found[i] -= gains.at(i, k) * torques[k];
    }
    return found;
}

void Linkage::begin() {
    const int links = count();
    speedsBefore_ = speeds_, anglesBefore_ = angles_;
    hasMoved_ = false;
    // What the weight and the turning do is taken from the middle of the part. Else a pendulum would gain energy.
    const std::vector<double> first = accelerations(now_, speeds_);
    std::vector<double> angles(links), speeds(links);
    for (int i = 0; i < links; ++i) {
        angles[i] = angles_[i] + speeds_[i] * seconds_ / 2;
        speeds[i] = speeds_[i] + first[i] * seconds_ / 2;
    }
    place(angles, next_);
    const std::vector<double> middle = accelerations(next_, speeds);

    inertia_ = inertiaAt(now_);
    hasGains_ = false;
    momentum_.assign(links, 0), pushed_.assign(links, 0), stoppedBefore_.assign(links, 0);
    for (int i = 0; i < links; ++i) {
        for (int k = 0; k < links; ++k) momentum_[i] += inertia_.at(i, k) * (speeds_[k] + middle[k] * seconds_);
        pushed_[i] = stoppedBefore_[i] = hinge(i).stopped;
    }
    settle();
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
    const int kMostRounds = 8;
    for (int round = 0; round < kMostRounds; ++round) {
        std::vector<double> driven(links);
        if (!hasGains_) gains_ = inertia_;
        for (int i = 0; i < links; ++i) {
            const Hinge& own = hinge(i);
            if (own.isOnPath) {
                driven[i] = kUnstoppable * (own.goal.speed + (own.goal.angle - anglesBefore_[i]) / seconds_);
                if (!hasGains_) gains_.at(i, i) += kUnstoppable;
                continue;
            }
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
        if (round + 1 == kMostRounds) break;
        for (int i = 0; i < links; ++i) {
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

void Linkage::push(int link, Vec3 newtonSeconds, Vec3 turning) {
    const int links = count();
    for (int k = link; k >= 0; k = above_[k]) {
        const double along = dot(now_.levers[link * links + k], newtonSeconds) + dot(now_.axes[k], turning);
        pushed_[k] += along;
        for (int i = 0; i < links; ++i) speeds_[i] += gains_.at(i, k) * along;
    }
}

std::vector<double> Linkage::speedsGained(int link, Vec3 newtonSeconds, Vec3 turning) const {
    const int links = count();
    std::vector<double> gained(links);
    for (int k = link; k >= 0; k = above_[k]) {
        const double along = dot(now_.levers[link * links + k], newtonSeconds) + dot(now_.axes[k], turning);
        for (int i = 0; i < links; ++i) gained[i] += gains_.at(i, k) * along;
    }
    return gained;
}

Twist Linkage::twistFor(int link, const std::vector<double>& speeds) const {
    Twist twist;
    for (int k = link; k >= 0; k = above_[k]) {
        twist.velocity = twist.velocity + now_.levers[link * count() + k] * speeds[k];
        twist.spin = twist.spin + now_.axes[k] * speeds[k];
    }
    return twist;
}

void Linkage::stopAtEnds() {
    for (int i = 0; i < count(); ++i) {
        Hinge& own = hinge(i);
        const double aboveLowest = angles_[i] - own.lowest, belowHighest = own.highest - angles_[i];
        const double sign = aboveLowest < belowHighest ? 1 : -1, gap = std::min(aboveLowest, belowHighest);
        if (std::isinf(gap) || own.isOnPath) continue;
        const double wanted = gap > 0 ? -gap / seconds_ : hasMoved_ ? 0 : std::min(-gap / seconds_, kFastestWayBack);
        const double before = own.stopped * sign;
        const double added =
            std::max(before + (wanted - sign * speeds_[i]) / gains_.at(i, i), 0.0) * sign - own.stopped;
        if (added == 0) continue;
        own.stopped += added;
        pushed_[i] += added;
        for (int k = 0; k < count(); ++k) speeds_[k] += gains_.at(k, i) * added;
    }
}

void Linkage::move(bool isPushed) {
    for (int i = 0; i < count(); ++i) isPushed |= hinge(i).stopped != 0;
    for (int i = 0; i < count(); ++i) {
        // Between the speeds before and after is where it is right for what changes evenly, and what is pushed must not go
        // farther than the push allows.
        const bool isAsAtItsEnd = isPushed || hinge(i).isOnPath;
        angles_[i] += seconds_ * (isAsAtItsEnd ? speeds_[i] : (speedsBefore_[i] + speeds_[i]) / 2);
    }
    place(angles_, next_);
    hasMoved_ = true;
}

// A blow is over at once. If the end stops pushed as hard again in the next part, they would throw things.
void Linkage::end(bool wasBlow) {
    for (int i = 0; i < count(); ++i) {
        Hinge& own = hinge(i);
        own.angle = angles_[i], own.speed = speeds_[i];
        if (wasBlow) own.stopped = stoppedBefore_[i];
        own.drive = own.motorTorque = 0;
        if (own.motor && !own.isOnPath) {
            own.drive = std::clamp(wantedDrive(i), -own.motor->mostDrive, own.motor->mostDrive);
            own.motorTorque = own.motor->stallTorque() * own.drive - own.motor->torqueLostPerSpeed() * speeds_[i];
        }
        own.goal.angle += own.goal.speed * seconds_;
    }
    std::swap(now_, next_);
}

}
