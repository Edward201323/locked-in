#include "camera.h"

#include <algorithm>
#include <cmath>

namespace {

const double kPi = 3.14159265358979323846;
const double kNearlyAbove = 80 * kPi / 180;
const double kEitherWay = 150 * kPi / 180;
const double kStep = 0.05;  // metres

double mix(double a, double b, double part) {
    return a + (b - a) * part;
}

double shorterWay(double turn) {
    return std::remainder(turn, 2 * kPi);
}

// From 0 to 1 while the time does, starting and stopping gently; and the time at which it has got so far.
double gently(double time) {
    const double t = std::min(std::max(time, 0.0), 1.0);
    return t * t * (3 - 2 * t);
}

double timeOf(double part) {
    return 0.5 - std::sin(std::asin(1 - 2 * part) / 3);
}

Vec3 direction(double azimuth, double elevation) {
    return {std::cos(elevation) * std::cos(azimuth), std::cos(elevation) * std::sin(azimuth), std::sin(elevation)};
}

}

// Nearly above the middle a small step changes the azimuth a lot, and going by it would make the picture spin. What one sees
// there is which way is up in the picture, so the heading says from which side one looks.
CameraGlide::Orbit CameraGlide::orbitOf(const CameraPose& pose) const {
    const Vec3 out = pose.eye - room_.middle;
    const double distance = length(out);
    if (distance < 1e-6) return {pose.heading + kPi, 0, 0, {}};
    const Vec3 toward = out * (1 / distance);
    const double elevation = std::asin(std::min(std::max(toward.z, -1.0), 1.0));
    const double azimuth = elevation > kNearlyAbove ? pose.heading + kPi : std::atan2(out.y, out.x);
    return {azimuth, elevation, distance, toward - direction(azimuth, elevation)};
}

CameraGlide::CameraGlide(const CameraPose& from, const CameraPose& to, const CameraRoom& room)
    : from_(from), to_(to), room_(room), start_(orbitOf(from)), stop_(orbitOf(to)) {
    straight_ = length(to.eye - from.eye) < kStep;
    turn_ = shorterWay(to.heading - from.heading);
    around_ = shorterWay(stop_.azimuth - start_.azimuth);
    // To the other side both ways are about as long. Then it is the one on which the arm stays in sight.
    if (std::fabs(around_) > kEitherWay && std::fabs(turn_) > kPi / 2 && around_ * turn_ < 0) around_ -= std::copysign(2 * kPi, around_);

    const double clear = room.clear;
    farthest_ = std::max(start_.distance, stop_.distance);
    if (std::min(start_.distance, stop_.distance) < clear) farthest_ = std::max(farthest_, 1.25 * clear);
    leaves_ = 0, arrives_ = 1;
    // Out to the farthest point and in again takes half the time each, if that is not one of the ends.
    const double half = farthest_ > std::max(start_.distance, stop_.distance) ? 0.5 : 1;
    if (start_.distance < clear) leaves_ = half * timeOf((clear - start_.distance) / (farthest_ - start_.distance));
    if (stop_.distance < clear) arrives_ = 1 - half * timeOf((clear - stop_.distance) / (farthest_ - stop_.distance));
}

CameraPose CameraGlide::at(double seconds) const {
    if (seconds <= 0) return from_;
    if (seconds >= kSeconds) return to_;
    const double time = seconds / kSeconds;
    if (straight_) {
        const double part = gently(time);
        return {from_.eye + (to_.eye - from_.eye) * part, from_.heading + turn_ * part, mix(from_.pitch, to_.pitch, part)};
    }

    double distance = mix(start_.distance, stop_.distance, gently(time));
    if (farthest_ > std::max(start_.distance, stop_.distance)) {
        distance = time < 0.5 ? mix(start_.distance, farthest_, gently(2 * time)) : mix(farthest_, stop_.distance, gently(2 * time - 1));
    }
    const double part = gently((time - leaves_) / (arrives_ - leaves_));
    // Somebody may have walked beside the table, lower than its top. From there it only goes up.
    const double lowest = mix(std::min(from_.eye.z, room_.lowest), std::min(to_.eye.z, room_.lowest), gently(time));
    const double least = std::min(std::max((lowest - room_.middle.z) / distance, -1.0), 1.0);
    Vec3 toward = normalize(direction(start_.azimuth + around_ * part, mix(start_.elevation, stop_.elevation, part)) +
                            start_.aside * (1 - part) + stop_.aside * part);
    if (toward.z < least) {
        const double wider = std::sqrt((1 - least * least) / std::max(1 - toward.z * toward.z, 1e-12));
        toward = {toward.x * wider, toward.y * wider, least};
    }
    return {room_.middle + toward * distance, from_.heading + turn_ * part, mix(from_.pitch, to_.pitch, part)};
}
