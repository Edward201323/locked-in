#include "camera.h"

#include <algorithm>
#include <cmath>

namespace {

const double kNearlyOverheadRadians = 80 * M_PI / 180;
const double kShortStepMetres = 0.05;
const double kPreferredArmClearanceMetres = 0.06;

double mix(double a, double b, double fraction) {
    return a + (b - a) * fraction;
}

double shortestTurn(double turnRadians) {
    return std::remainder(turnRadians, 2 * M_PI);
}

double smoothstep(double time) {
    const double t = std::min(std::max(time, 0.0), 1.0);
    return t * t * (3 - 2 * t);
}

double inverseSmoothstep(double fraction) {
    return 0.5 - std::sin(std::asin(1 - 2 * fraction) / 3);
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
    const double azimuth = index * M_PI * (3 - std::sqrt(5.0));
    return direction(azimuth, std::asin(2 * (index + 0.5) / count - 1));
}

Vec3 withHeightAtLeast(Vec3 unit, double leastZ, double fallbackAzimuth) {
    const bool isTooLow = unit.z < leastZ;
    if (!isTooLow) return unit;
    const bool pointsStraightDown = 1 + unit.z < 1e-12;
    const Vec3 level = pointsStraightDown ? direction(fallbackAzimuth, 0) : normalize({unit.x, unit.y, 0});
    return level * std::sqrt(1 - leastZ * leastZ) + Vec3{0, 0, leastZ};
}

}

CameraGlide::Orbit CameraGlide::orbitOf(const CameraPose& pose) const {
    const Vec3 fromArmCentre = pose.eye - limits_.armCentre;
    const double distance = length(fromArmCentre);
    const double azimuthFromHeading = pose.headingRadians + M_PI;
    if (distance < 1e-6) return {azimuthFromHeading, 0, 0, {}, {}};

    const Vec3 outward = fromArmCentre * (1 / distance);
    const double elevation = std::asin(std::min(std::max(outward.z, -1.0), 1.0));
    const bool isNearlyOverhead = elevation > kNearlyOverheadRadians;
    const bool isOnAxis = std::hypot(fromArmCentre.x, fromArmCentre.y) < 1e-6;
    const double azimuth =
        isNearlyOverhead || isOnAxis ? azimuthFromHeading : std::atan2(fromArmCentre.y, fromArmCentre.x);
    const Vec3 directionCorrection = isNearlyOverhead ? outward - direction(azimuth, elevation) : Vec3{};
    return {azimuth, elevation, distance, directionCorrection, {}};
}

CameraGlide::Orbit CameraGlide::orbitAroundArm(const CameraPose& pose, const std::vector<Vec3>& armPoints) const {
    const Orbit straight = orbitOf(pose);
    if (straight.distance >= limits_.clearRadiusMetres) return straight;

    double preferredClearance = kPreferredArmClearanceMetres;
    for (const Vec3& point : armPoints) {
        preferredClearance = std::min(preferredClearance, 0.99 * length(point - pose.eye));
    }
    auto clearanceOnWayTo = [&](Vec3 exit) {
        double clearance = preferredClearance;
        for (const Vec3& point : armPoints) clearance = std::min(clearance, distanceToSegment(point, pose.eye, exit));
        return clearance;
    };

    const Vec3 outward = direction(straight.azimuth, straight.elevation) + straight.directionCorrection;
    double bestClearance = clearanceOnWayTo(limits_.armCentre + outward * limits_.clearRadiusMetres);
    if (bestClearance >= preferredClearance) return straight;

    const int kTriedDirections = 200;
    double leastBend = 0;
    std::optional<Vec3> bestExit;
    for (int i = 0; i < kTriedDirections; ++i) {
        const Vec3 toward = evenlySpreadDirection(i, kTriedDirections);
        const Vec3 exit = limits_.armCentre + toward * limits_.clearRadiusMetres;
        if (exit.z < limits_.lowestEyeMetres) continue;
        const double clearance = clearanceOnWayTo(exit);
        const double bend = 1 - dot(toward, outward);
        const bool isBetter = clearance > bestClearance || (clearance == bestClearance && bend < leastBend);
        if (!isBetter) continue;
        bestClearance = clearance;
        leastBend = bend;
        bestExit = exit;
    }
    if (!bestExit) return straight;
    Orbit aroundArm = orbitOf({*bestExit, pose.headingRadians, pose.pitchRadians});
    aroundArm.distance = straight.distance;
    aroundArm.exitAroundArm = bestExit;
    return aroundArm;
}

CameraGlide::CameraGlide(const CameraPose& from, const CameraPose& to, const GlideLimits& limits,
                         const std::vector<Vec3>& armPoints)
    : from_(from),
      to_(to),
      limits_(limits),
      start_(orbitAroundArm(from, armPoints)),
      stop_(orbitAroundArm(to, armPoints)) {
    isShortStep_ = length(to.eye - from.eye) < kShortStepMetres;
    headingChange_ = shortestTurn(to.headingRadians - from.headingRadians);
    azimuthChange_ = shortestTurn(stop_.azimuth - start_.azimuth);

    const double clear = limits.clearRadiusMetres;
    farthestDistance_ = std::max(start_.distance, stop_.distance);
    if (std::min(start_.distance, stop_.distance) < clear) {
        farthestDistance_ = std::max(farthestDistance_, 1.25 * clear);
    }

    leavesArmAtFraction_ = 0;
    reachesArmAtFraction_ = 1;
    const double timePerLeg = backsOutMidway() ? 0.5 : 1;
    if (start_.distance < clear) {
        leavesArmAtFraction_ = timePerLeg * legFractionAtClearDistance(start_.distance);
    }
    if (stop_.distance < clear) {
        reachesArmAtFraction_ = 1 - timePerLeg * legFractionAtClearDistance(stop_.distance);
    }
}

bool CameraGlide::backsOutMidway() const {
    return farthestDistance_ > std::max(start_.distance, stop_.distance);
}

double CameraGlide::legFractionAtClearDistance(double closeDistance) const {
    return inverseSmoothstep((limits_.clearRadiusMetres - closeDistance) / (farthestDistance_ - closeDistance));
}

double CameraGlide::distanceAt(double timeFraction) const {
    if (!backsOutMidway()) return mix(start_.distance, stop_.distance, smoothstep(timeFraction));
    if (timeFraction < 0.5) return mix(start_.distance, farthestDistance_, smoothstep(2 * timeFraction));
    return mix(farthestDistance_, stop_.distance, smoothstep(2 * timeFraction - 1));
}

Vec3 CameraGlide::eyeOnWayAroundArm(const Orbit& orbit, Vec3 eyeNearArm, double distance) const {
    const double fraction = (distance - orbit.distance) / (limits_.clearRadiusMetres - orbit.distance);
    return eyeNearArm + (*orbit.exitAroundArm - eyeNearArm) * fraction;
}

CameraPose CameraGlide::shortStepAt(double timeFraction) const {
    const double fraction = smoothstep(timeFraction);
    return {from_.eye + (to_.eye - from_.eye) * fraction, from_.headingRadians + headingChange_ * fraction,
            mix(from_.pitchRadians, to_.pitchRadians, fraction)};
}

CameraPose CameraGlide::circlingAt(double timeFraction, double distance) const {
    const double fraction =
        smoothstep((timeFraction - leavesArmAtFraction_) / (reachesArmAtFraction_ - leavesArmAtFraction_));
    const double azimuth = start_.azimuth + azimuthChange_ * fraction;
    const double elevation = mix(start_.elevation, stop_.elevation, fraction);
    const Vec3 outward = normalize(direction(azimuth, elevation) + start_.directionCorrection * (1 - fraction) +
                                   stop_.directionCorrection * fraction);

    const double lowestAtStart = std::min(from_.eye.z, limits_.lowestEyeMetres);
    const double lowestAtStop = std::min(to_.eye.z, limits_.lowestEyeMetres);
    const double lowest = mix(lowestAtStart, lowestAtStop, smoothstep(timeFraction));
    const double leastZ = std::min(std::max((lowest - limits_.armCentre.z) / distance, -1.0), 1.0);
    const Vec3 raised = withHeightAtLeast(outward, leastZ, azimuth);
    return {limits_.armCentre + raised * distance, from_.headingRadians + headingChange_ * fraction,
            mix(from_.pitchRadians, to_.pitchRadians, fraction)};
}

CameraPose CameraGlide::at(double seconds) const {
    if (seconds <= 0) return from_;
    if (seconds >= kDurationSeconds) return to_;
    const double timeFraction = seconds / kDurationSeconds;
    if (isShortStep_) return shortStepAt(timeFraction);

    const double distance = distanceAt(timeFraction);
    if (start_.exitAroundArm && timeFraction < leavesArmAtFraction_) {
        return {eyeOnWayAroundArm(start_, from_.eye, distance), from_.headingRadians, from_.pitchRadians};
    }
    if (stop_.exitAroundArm && timeFraction > reachesArmAtFraction_) {
        return {eyeOnWayAroundArm(stop_, to_.eye, distance), from_.headingRadians + headingChange_, to_.pitchRadians};
    }
    return circlingAt(timeFraction, distance);
}
