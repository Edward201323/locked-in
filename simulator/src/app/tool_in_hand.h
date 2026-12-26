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

struct LiftDrag {
    int partId;
    Vec3 grabbedAt;
    double heightUnderMouse;  // On the vertical line through grabbedAt.
    double partUpBefore;
};

// The drag was given up, but the mouse is still down.
struct GivenUp {};

struct ToolInHand {
    void take(Tool next) { *this = {next, {}}; }

    // The camera turns with the mouse otherwise.
    bool holdsSomething() const {
        return !std::holds_alternative<std::monostate>(grip) && !std::holds_alternative<PressInView>(grip);
    }

    Tool tool = Tool::Move;
    std::variant<std::monostate, PressInView, LevelDrag, LiftDrag, GivenUp> grip;
};
