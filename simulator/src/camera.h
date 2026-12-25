#pragma once

#include <optional>
#include <vector>

#include "math3d.h"

struct CameraPose {
    Vec3 eye;
    double heading = 0, pitch = 0;
};

inline bool operator==(const CameraPose& a, const CameraPose& b) {
    return length(a.eye - b.eye) == 0 && a.heading == b.heading && a.pitch == b.pitch;
}

struct CameraRoom {
    Vec3 middle;
    double clear;
    double lowest;
};

class CameraGlide {
public:
    static constexpr double kSeconds = 0.5;

    CameraGlide(const CameraPose& from, const CameraPose& to, const CameraRoom& room,
                const std::vector<Vec3>& armPoints = {});

    CameraPose at(double seconds) const;
    const CameraPose& end() const { return to_; }

private:
    struct Orbit {
        double azimuth, elevation, distance;
        Vec3 directionCorrection;
        std::optional<Vec3> exitAroundArm;
    };

    Orbit orbitOf(const CameraPose& pose) const;
    Orbit orbitAroundArm(const CameraPose& pose, const std::vector<Vec3>& armPoints) const;

    bool backsOutMidway() const;
    double legFractionAtClearDistance(double closeDistance) const;
    double distanceAt(double timeFraction) const;
    Vec3 eyeOnWayAroundArm(const Orbit& orbit, Vec3 eyeNearArm, double distance) const;
    CameraPose shortStepAt(double timeFraction) const;
    CameraPose circlingAt(double timeFraction, double distance) const;

    CameraPose from_, to_;
    CameraRoom room_;
    Orbit start_, stop_;
    bool isShortStep_;
    double farthestDistance_;
    double azimuthChange_, headingChange_;
    double leavesArmAtFraction_, reachesArmAtFraction_;
};
