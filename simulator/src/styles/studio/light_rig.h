#pragma once

#include <vector>

#include "../../math3d.h"

namespace studio {

// One small piece of something that lights the scene. Its light falls off with the square of the distance:
// a surface facing it gets power / distance^2.
struct LightPoint {
    Vec3 position;
    Vec3 power;
    double solidAngle;  // how much of the hemisphere it stands for, for light coming off whatever is in its way; 0: none
};

struct Softbox {
    Vec3 centre, across, up;  // across and up reach from the middle to the edges
    Vec3 radiance;
};

// The studio: softboxes that cast the shadows one can see, and a "dome" of light coming back from the walls, ceiling
// and paper. The dome's last points are under the table's height; they stand for directions only, because what comes
// from there depends on what the table and the paper get themselves.
const int kSoftboxPoints = 48, kDomePoints = 96, kBelowPoints = 32;
const int kLightPoints = kSoftboxPoints + kDomePoints + kBelowPoints;

// A softbox is brightest in front of its lamp. The main one lights the scene from this part of its width and height only,
// so that the arm's shadow says how high the gripper is: smaller is clearer, and at some point no longer soft.
const double kLampPart = 0.35;

std::vector<Softbox> softboxes();
Vec3 domeRadiance(Vec3 direction);
std::vector<LightPoint> lightPoints();

}
