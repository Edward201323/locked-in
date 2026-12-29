#pragma once

#include <optional>
#include <variant>

#include "../camera.h"

enum class Tool { Select, Move, Scale, Rotate };

// The mouse went down on a part, or beside them all. That was a click if the camera has not turned when it is let go.
struct PressInView {
    std::optional<int> partId;
    CameraPose cameraBefore;
};

struct LevelDrag {
    int partId;
    Vec3 grabbedAt;
    double partXBefore, partYBefore;
    double pressedX, pressedY;
    bool isClick = true;  // Until the mouse has moved.
};

struct ArrowDrag {
    int partId;
    int axis;
    int end;
    Vec3 along;
    Vec3 grabbedAt;
    double underMouseBefore;
    Vec3 placeBefore;
    double pressedX = 0, pressedY = 0;
    std::optional<int> partBehind = std::nullopt;
    bool isClick = true;
};

struct LampDrag {
    Vec3 lampBefore;
    Vec3 grabbedAt;
    Vec3 facing;
};

// The handle on a side of the part, with the Scale tool.
struct SideDrag {
    int partId;
    int axis;  // Of the part's own: 0 is x.
    int end;   // 1 is the side towards the axis, -1 the other one.
    Vec3 outwards;
    double awayFromSide;
    Vec3 grabbedAt;
};

struct Ring {
    Vec3 middle;
    Vec3 about;
    Vec3 atZero;  // From the middle to where the degrees begin.
    double radiusMetres;
};

// A ring of the Rotate tool. It stays where it is until it is let go.
struct RingDrag {
    int partId;
    int axis;  // Which number of Rotation it changes.
    Ring ring;
    double degreesUnderMouse;
    double turnedDegrees = 0;
};

// The drag was given up, but the mouse is still down.
struct GivenUp {};

using Grip = std::variant<std::monostate, PressInView, LevelDrag, ArrowDrag, LampDrag, SideDrag, RingDrag, GivenUp>;

struct ToolInHand {
    void take(Tool next) { *this = {next, {}}; }

    // The camera turns with the mouse otherwise.
    bool holdsSomething() const {
        return !std::holds_alternative<std::monostate>(grip) && !std::holds_alternative<PressInView>(grip);
    }

    Tool tool = Tool::Move;
    Grip grip;
};
