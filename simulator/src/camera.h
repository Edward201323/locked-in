#pragma once

#include <optional>
#include <vector>

#include "math3d.h"

struct CameraPose {
    Vec3 eye;
    double headingRadians = 0, pitchRadians = 0;
};

inline bool operator==(const CameraPose& a, const CameraPose& b) {
    return length(a.eye - b.eye) == 0 && a.headingRadians == b.headingRadians && a.pitchRadians == b.pitchRadians;
}

// From where and how a picture is taken. A CameraPose always stands upright, this may lean to a side.
struct Viewpoint {
    Vec3 eye, target;
    Vec3 up;  // What stands upright in the picture. It need not be square to the line of sight.
    double verticalFovRadians;
};

struct GlideLimits {
    Vec3 armCentre;
    double clearRadiusMetres;
    double lowestEyeMetres;
};

class CameraGlide {
public:
    static constexpr double kDurationSeconds = 0.5;

    CameraGlide(const CameraPose& from, const CameraPose& to, const GlideLimits& limits,
                const std::vector<Vec3>& armPoints = {});

    CameraPose at(double seconds) const;
    const CameraPose& destination() const { return to_; }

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
    GlideLimits limits_;
    Orbit start_, stop_;
    bool isShortStep_;
    double farthestDistance_;
    double azimuthChange_, headingChange_;
    double leavesArmAtFraction_, reachesArmAtFraction_;
};
