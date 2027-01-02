#pragma once

#include <vector>

enum class Icon {
    Home,
    Toolbox,
    World,
    Arm,
    Recordings,
    View,
    Settings,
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
    Pad,
    Pencil,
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
using IconStroke = std::vector<IconPoint>;

constexpr double kIconUnitsAcross = 24;
constexpr double kIconStrokeUnits = 1.6;

const std::vector<IconStroke>& strokesOf(Icon icon);

enum class Picture { Box, Ball, Cylinder, Cup, Bin, BoxWithLid, CabinetWithDoor, CabinetWithDrawer, Button, Switch, Knob, Table, Robot, File, Pad, Pencil };

struct PaintedShape {
    unsigned int rgb;
    IconStroke convexOutlineOrLine;
    double lineWidth = 0;
};

constexpr double kPictureUnitsAcross = 100;
constexpr double kPictureUnitsDown = 76;

const std::vector<PaintedShape>& shapesBackToFront(Picture picture);
