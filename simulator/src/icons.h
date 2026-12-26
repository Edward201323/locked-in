#pragma once

#include <vector>

enum class Icon {
    Home,
    Toolbox,
    World,
    Arm,
    Recordings,
    View,
    Keys,
    Select,
    Move,
    Scale,
    Rotate,
    Box,
    Ball,
    Cylinder,
    Table,
    Mesh,
    Joint,
    Hide,
    Show,
    Right,
    Down,
};

struct IconPoint {
    double x, y;
};
using IconStroke = std::vector<IconPoint>;  // A line through these points, or a dot if there is only one.

constexpr double kIconUnitsAcross = 24;
constexpr double kIconStrokeUnits = 1.6;

const std::vector<IconStroke>& strokesOf(Icon icon);
