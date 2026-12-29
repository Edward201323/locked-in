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
    Cup,
    Bin,
    BoxWithLid,
    CabinetWithDoor,
    CabinetWithDrawer,
    Button,
    Switch,
    Knob,
    Table,
    Mesh,
    Joint,
    Lamp,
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

// What a thing in the Toolbox looks like, in colours.
enum class Picture { Box, Ball, Cylinder, Cup, Bin, BoxWithLid, CabinetWithDoor, CabinetWithDrawer, Button, Switch, Knob, Table, Robot, File };

struct PaintedShape {
    unsigned int rgb;
    IconStroke outline;      // Without dents. It is filled,
    double strokeWidth = 0;  // or drawn as a line of this width with round ends.
};

constexpr double kPictureUnitsAcross = 100;
constexpr double kPictureUnitsDown = 76;

// Each lies over those before it.
const std::vector<PaintedShape>& shapesOf(Picture picture);
