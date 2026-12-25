#pragma once

#include "math3d.h"

// Where the picture is taken from: the eye, which way it faces round the vertical, and how far up it looks, in radians.
struct CameraPose {
    Vec3 eye;
    double heading = 0, pitch = 0;
};

inline bool operator==(const CameraPose& a, const CameraPose& b) {
    return length(a.eye - b.eye) == 0 && a.heading == b.heading && a.pitch == b.pitch;
}

// What a camera that moves by itself has to keep clear of.
struct CameraRoom {
    Vec3 middle;       // it circles round this point
    double clear;      // this far from there nothing is in its way, whatever the arm does
    double lowest;     // it does not go under this height, which is just above the table
};

// The way from one pose to another, for each moment on it. It circles round the arm the shorter way, turning evenly from the one
// direction of sight to the other. From a place the arm can reach it backs out first, and to such a place it goes in last.
class CameraGlide {
public:
    static constexpr double kSeconds = 0.5;

    CameraGlide(const CameraPose& from, const CameraPose& to, const CameraRoom& room);

    // So long after it began. From kSeconds on that is exactly where it was to go.
    CameraPose at(double seconds) const;
    const CameraPose& end() const { return to_; }

private:
    struct Orbit {
        double azimuth, elevation, distance;
        Vec3 aside;  // from the direction these angles give to the real one; nothing, except nearly above the middle
    };

    Orbit orbitOf(const CameraPose& pose) const;

    CameraPose from_, to_;
    CameraRoom room_;
    Orbit start_, stop_;
    bool straight_;             // it is only a step
    double farthest_;           // how far out it goes on its way
    double around_, turn_;      // how far the eye circles and the direction of sight turns
    double leaves_, arrives_;   // when it is clear of the arm, as parts of the whole time
};
