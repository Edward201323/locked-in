#include "camera.h"

#include <algorithm>
#include <cmath>

namespace {

const double kNearlyOverheadRadians = 80 * M_PI / 180;
const double kShortStepMetres = 0.05;
const double kWantedArmClearanceMetres = 0.06;

double mix(double a, double b, double part) {
    return a + (b - a) * part;
}

double shorterTurn(double turn) {
    return std::remainder(turn, 2 * M_PI);
}

double smoothstep(double time) {
    const double t = std::min(std::max(time, 0.0), 1.0);
    return t * t * (3 - 2 * t);
}

double inverseSmoothstep(double part) {
    return 0.5 - std::sin(std::asin(1 - 2 * part) / 3);
}

double distanceToSegment(Vec3 point, Vec3 from, Vec3 to) {
    const Vec3 way = to - from;
    const double along = std::min(std::max(dot(point - from, way) / std::max(dot(way, way), 1e-12), 0.0), 1.0);
    return length(from + way * along - point);
}

Vec3 direction(double azimuth, double elevation) {
    return {std::cos(elevation) * std::cos(azimuth), std::cos(elevation) * std::sin(azimuth), std::sin(elevation)};
}

Vec3 evenlySpreadDirection(int index, int count) {
    const double goldenAngleTurns = index * M_PI * (3 - std::sqrt(5.0));
    return direction(goldenAngleTurns, std::asin(2 * (index + 0.5) / count - 1));
}

Vec3 withHeightAtLeast(Vec3 unit, double leastZ, double fallbackAzimuth) {
    if (!(unit.z < leastZ)) return unit;
    const bool pointsStraightDown = 1 + unit.z < 1e-12;
    const Vec3 level = pointsStraightDown ? direction(fallbackAzimuth, 0) : normalize({unit.x, unit.y, 0});
    return level * std::sqrt(1 - leastZ * leastZ) + Vec3{0, 0, leastZ};
}

}

CameraGlide::Orbit CameraGlide::orbitOf(const CameraPose& pose) const {
    const Vec3 fromMiddle = pose.eye - room_.middle;
    const double distance = length(fromMiddle);
    const double azimuthFromHeading = pose.heading + M_PI;
    if (distance < 1e-6) return {azimuthFromHeading, 0, 0, {}, {}};

    const Vec3 outward = fromMiddle * (1 / distance);
    const double elevation = std::asin(std::min(std::max(outward.z, -1.0), 1.0));
    const bool isNearlyOverhead = elevation > kNearlyOverheadRadians;
    const bool isOnAxis = std::hypot(fromMiddle.x, fromMiddle.y) < 1e-6;
    const double azimuth =
        isNearlyOverhead || isOnAxis ? azimuthFromHeading : std::atan2(fromMiddle.y, fromMiddle.x);
    const Vec3 offsetFromAngles = isNearlyOverhead ? outward - direction(azimuth, elevation) : Vec3{};
    return {azimuth, elevation, distance, offsetFromAngles, {}};
}

CameraGlide::Orbit CameraGlide::orbitPastArm(const CameraPose& pose, const std::vector<Vec3>& armPoints) const {
    const Orbit straight = orbitOf(pose);
    if (straight.distance >= room_.clear) return straight;

    double wantedClearance = kWantedArmClearanceMetres;
    for (const Vec3& point : armPoints) wantedClearance = std::min(wantedClearance, 0.99 * length(point - pose.eye));
    auto clearanceOnWayTo = [&](Vec3 exit) {
        double clearance = wantedClearance;
        for (const Vec3& point : armPoints) clearance = std::min(clearance, distanceToSegment(point, pose.eye, exit));
        return clearance;
    };

    const Vec3 outward = direction(straight.azimuth, straight.elevation) + straight.offsetFromAngles;
    double bestClearance = clearanceOnWayTo(room_.middle + outward * room_.clear);
    if (bestClearance >= wantedClearance) return straight;

    const int kTriedDirections = 200;
    double leastBend = 0;
    std::optional<Vec3> bestExit;
    for (int i = 0; i < kTriedDirections; ++i) {
        const Vec3 toward = evenlySpreadDirection(i, kTriedDirections);
        const Vec3 exit = room_.middle + toward * room_.clear;
        if (exit.z < room_.lowest) continue;
        const double clearance = clearanceOnWayTo(exit);
        const double bend = 1 - dot(toward, outward);
        const bool isBetter = clearance > bestClearance || (clearance == bestClearance && bend < leastBend);
        if (!isBetter) continue;
        bestClearance = clearance;
        leastBend = bend;
        bestExit = exit;
    }
    if (!bestExit) return straight;
    Orbit pastArm = orbitOf({*bestExit, pose.heading, pose.pitch});
    pastArm.distance = straight.distance;
    pastArm.exitPastArm = bestExit;
    return pastArm;
}

CameraGlide::CameraGlide(const CameraPose& from, const CameraPose& to, const CameraRoom& room,
                         const std::vector<Vec3>& armPoints)
    : from_(from), to_(to), room_(room), start_(orbitPastArm(from, armPoints)), stop_(orbitPastArm(to, armPoints)) {
    isShortStep_ = length(to.eye - from.eye) < kShortStepMetres;
    headingChange_ = shorterTurn(to.heading - from.heading);
    azimuthChange_ = shorterTurn(stop_.azimuth - start_.azimuth);

    const double clear = room.clear;
    farthestDistance_ = std::max(start_.distance, stop_.distance);
    if (std::min(start_.distance, stop_.distance) < clear) {
        farthestDistance_ = std::max(farthestDistance_, 1.25 * clear);
    }

    leavesArmAtFraction_ = 0;
    reachesArmAtFraction_ = 1;
    const double timePerLeg = backsOutMidway() ? 0.5 : 1;
    if (start_.distance < clear) {
        const double part = (clear - start_.distance) / (farthestDistance_ - start_.distance);
        leavesArmAtFraction_ = timePerLeg * inverseSmoothstep(part);
    }
    if (stop_.distance < clear) {
        const double part = (clear - stop_.distance) / (farthestDistance_ - stop_.distance);
        reachesArmAtFraction_ = 1 - timePerLeg * inverseSmoothstep(part);
    }
}

bool CameraGlide::backsOutMidway() const {
    return farthestDistance_ > std::max(start_.distance, stop_.distance);
}

double CameraGlide::distanceAt(double timeFraction) const {
    if (!backsOutMidway()) return mix(start_.distance, stop_.distance, smoothstep(timeFraction));
    if (timeFraction < 0.5) return mix(start_.distance, farthestDistance_, smoothstep(2 * timeFraction));
    return mix(farthestDistance_, stop_.distance, smoothstep(2 * timeFraction - 1));
}

Vec3 CameraGlide::eyeOnWayPastArm(const Orbit& orbit, Vec3 closeEye, double distance) const {
    const double part = (distance - orbit.distance) / (room_.clear - orbit.distance);
    return closeEye + (*orbit.exitPastArm - closeEye) * part;
}

CameraPose CameraGlide::shortStepAt(double timeFraction) const {
    const double part = smoothstep(timeFraction);
    return {from_.eye + (to_.eye - from_.eye) * part, from_.heading + headingChange_ * part,
            mix(from_.pitch, to_.pitch, part)};
}

CameraPose CameraGlide::circlingAt(double timeFraction, double distance) const {
    const double part =
        smoothstep((timeFraction - leavesArmAtFraction_) / (reachesArmAtFraction_ - leavesArmAtFraction_));
    const double azimuth = start_.azimuth + azimuthChange_ * part;
    const double elevation = mix(start_.elevation, stop_.elevation, part);
    const Vec3 outward = normalize(direction(azimuth, elevation) + start_.offsetFromAngles * (1 - part) +
                                   stop_.offsetFromAngles * part);

    const double lowestAtStart = std::min(from_.eye.z, room_.lowest);
    const double lowestAtStop = std::min(to_.eye.z, room_.lowest);
    const double lowest = mix(lowestAtStart, lowestAtStop, smoothstep(timeFraction));
    const double leastZ = std::min(std::max((lowest - room_.middle.z) / distance, -1.0), 1.0);
    const Vec3 raised = withHeightAtLeast(outward, leastZ, azimuth);
    return {room_.middle + raised * distance, from_.heading + headingChange_ * part,
            mix(from_.pitch, to_.pitch, part)};
}

CameraPose CameraGlide::at(double seconds) const {
    if (seconds <= 0) return from_;
    if (seconds >= kSeconds) return to_;
    const double timeFraction = seconds / kSeconds;
    if (isShortStep_) return shortStepAt(timeFraction);

    const double distance = distanceAt(timeFraction);
    if (start_.exitPastArm && timeFraction < leavesArmAtFraction_) {
        return {eyeOnWayPastArm(start_, from_.eye, distance), from_.heading, from_.pitch};
    }
    if (stop_.exitPastArm && timeFraction > reachesArmAtFraction_) {
        return {eyeOnWayPastArm(stop_, to_.eye, distance), from_.heading + headingChange_, to_.pitch};
    }
    return circlingAt(timeFraction, distance);
}
