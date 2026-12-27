#pragma once

#include <optional>
#include <vector>

#include "rigid.h"

namespace physics {

enum class OpenableKind { BoxWithLid, CabinetWithDoor, CabinetWithDrawer };
enum class Moves { Light, Normal, Stiff };  // How hard it is to open.
enum class HingeSide { Right, Left };  // Of a door, as whoever stands before it sees it.

// A bar that is held at both ends, away from what it is on. The SO-101's fingers are 15 mm wide, they open to more than
// 60 mm, and close around the bar with their tips behind it.
struct HandleMeasures {
    double length = 0.05, height = 0.035;
    double barThickness = 0.01, endThickness = 0.008;
};
inline constexpr HandleMeasures kBarHandle;

// The measures of something that opens: a frame that stands, and one piece that hangs on it, with a handle. Its front looks
// along -x, and its middle is at the origin. What it weighs, how it touches and how it is drawn all come from here.
struct OpenableForm {
    struct Block {
        Vec3 size;
        Pose at;  // Its middle.
    };
    OpenableKind kind = OpenableKind::BoxWithLid;
    double wall = 0;
    Block frame;                  // A bin, open at the top of its own axes.
    Block front;                  // The lid, the door, or what one sees of the drawer while it is shut. It is solid.
    std::optional<Block> drawer;  // A bin behind that front.
    Pose handle;                  // It stands on the plane z = 0 there, and its bar goes along y.
    Pose hinge;                   // The piece turns about this z, or slides along it.
    bool slides = false;
    double highest = 0;           // How far it opens, in radians or metres.
};

// `size` is that of the thing while it is shut, without its handle.
OpenableForm formOf(OpenableKind kind, Vec3 size, double wall, HingeSide side = HingeSide::Right);

// So that the arm can take the handle, and something fits inside.
Vec3 smallestSizeOf(OpenableKind kind, double wall);

// Where the moving piece is in the frame's axes. While it is shut both have the same axes.
Pose openedBy(const OpenableForm& form, double opened);

double volumeOf(const OpenableForm& form);

// Each in its own axes. The farthest point in any direction is always one of them.
std::vector<Vec3> cornersOfFrame(const OpenableForm& form);
std::vector<Vec3> cornersOfMoving(const OpenableForm& form);  // With its handle.

}
