#include "camera.h"

#include <algorithm>
#include <cmath>

namespace {

const double kPi = 3.14159265358979323846;
const double kNearlyAbove = 80 * kPi / 180;
const double kStep = 0.05;   // metres
const double kBerth = 0.06;  // from the arm, if there is so much room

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

double distanceToLine(Vec3 point, Vec3 from, Vec3 to) {
    const Vec3 way = to - from;
    const double along = std::min(std::max(dot(point - from, way) / std::max(dot(way, way), 1e-12), 0.0), 1.0);
    return length(from + way * along - point);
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
    const bool onAxis = std::hypot(out.x, out.y) < 1e-6;
    const double azimuth = elevation > kNearlyAbove || onAxis ? pose.heading + kPi : std::atan2(out.y, out.x);
    return {azimuth, elevation, distance, elevation > kNearlyAbove ? toward - direction(azimuth, elevation) : Vec3{}};
}

CameraGlide::Orbit CameraGlide::orbitPast(const CameraPose& pose, const std::vector<Vec3>& arm) const {
    const Orbit straight = orbitOf(pose);
    if (straight.distance >= room_.clear) return straight;
    double wanted = kBerth;
    for (const Vec3& point : arm) wanted = std::min(wanted, 0.99 * length(point - pose.eye));
    auto berthOf = [&](Vec3 gate) {
        double berth = wanted;
        for (const Vec3& point : arm) berth = std::min(berth, distanceToLine(point, pose.eye, gate));
        return berth;
    };
    const Vec3 outward = direction(straight.azimuth, straight.elevation) + straight.aside;
    double best = berthOf(room_.middle + outward * room_.clear), bend = 0;
    if (best >= wanted) return straight;
    // Lines to points spread evenly all round: the one with the most room, and of those with enough the one that bends the least.
    Orbit past = straight;
    const int kLines = 200;
    for (int i = 0; i < kLines; ++i) {
        const Vec3 toward = direction(i * kPi * (3 - std::sqrt(5.0)), std::asin(2 * (i + 0.5) / kLines - 1)), gate = room_.middle + toward * room_.clear;
        if (gate.z < room_.lowest) continue;
        const double berth = berthOf(gate), bends = 1 - dot(toward, outward);
        if (berth < best || (berth == best && bends >= bend)) continue;
        best = berth, bend = bends;
        past = orbitOf({gate, pose.heading, pose.pitch});
        past.distance = straight.distance, past.past = true, past.gate = gate;
    }
    return past;
}

CameraGlide::CameraGlide(const CameraPose& from, const CameraPose& to, const CameraRoom& room, const std::vector<Vec3>& arm)
    : from_(from), to_(to), room_(room), start_(orbitPast(from, arm)), stop_(orbitPast(to, arm)) {
    straight_ = length(to.eye - from.eye) < kStep;
    turn_ = shorterWay(to.heading - from.heading);
    around_ = shorterWay(stop_.azimuth - start_.azimuth);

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
    if (start_.past && time < leaves_) {
        return {from_.eye + (start_.gate - from_.eye) * ((distance - start_.distance) / (room_.clear - start_.distance)), from_.heading, from_.pitch};
    }
    if (stop_.past && time > arrives_) {
        return {to_.eye + (stop_.gate - to_.eye) * ((distance - stop_.distance) / (room_.clear - stop_.distance)), from_.heading + turn_, to_.pitch};
    }
    const double part = gently((time - leaves_) / (arrives_ - leaves_)), azimuth = start_.azimuth + around_ * part;
    // Somebody may have walked beside the table, lower than its top. From there it only goes up.
    const double lowest = mix(std::min(from_.eye.z, room_.lowest), std::min(to_.eye.z, room_.lowest), gently(time));
    const double least = std::min(std::max((lowest - room_.middle.z) / distance, -1.0), 1.0);
    Vec3 toward = normalize(direction(azimuth, mix(start_.elevation, stop_.elevation, part)) +
                            start_.aside * (1 - part) + stop_.aside * part);
    if (toward.z < least) {
        const Vec3 level = 1 + toward.z < 1e-12 ? direction(azimuth, 0) : normalize({toward.x, toward.y, 0});  // straight down says nothing
        toward = level * std::sqrt(1 - least * least) + Vec3{0, 0, least};
    }
    return {room_.middle + toward * distance, from_.heading + turn_ * part, mix(from_.pitch, to_.pitch, part)};
}
