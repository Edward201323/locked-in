#pragma once

#include <optional>
#include <variant>

#include "../camera.h"

enum class Tool { Select, Move, Scale, Rotate };

struct PressInView {
    std::optional<int> partId;
    CameraPose cameraBefore;
};

struct LevelDrag {
    int partId;
    Vec3 grabbedAt;
    double partXBefore, partYBefore;
    double pressedX, pressedY;
    bool isClickSoFar = true;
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
    bool isClickSoFar = true;
};

struct LampDrag {
    Vec3 lampBefore;
    Vec3 grabbedAt;
    Vec3 facing;
};

struct SideDrag {
    int partId;
    int axis;
    int end;
    Vec3 outwards;
    double awayFromSide;
    Vec3 grabbedAt;
};

struct Ring {
    Vec3 middle;
    Vec3 about;
    Vec3 towardsZeroDegrees;
    double radiusMetres;
};

struct RingDrag {
    int partId;
    int axis;
    Ring ring;
    double degreesUnderMouse;
    double turnedDegrees = 0;
};

struct GivenUp {};

using Grip = std::variant<std::monostate, PressInView, LevelDrag, ArrowDrag, LampDrag, SideDrag, RingDrag, GivenUp>;

struct ToolInHand {
    void take(Tool next) { *this = {next, {}}; }

    bool holdsSomething() const {
        return !std::holds_alternative<std::monostate>(grip) && !std::holds_alternative<PressInView>(grip);
    }

    Tool tool = Tool::Move;
    Grip grip;
};
