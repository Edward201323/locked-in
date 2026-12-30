#pragma once

#include <optional>
#include <vector>

#include "rigid.h"

namespace physics {

enum class OpenableKind { BoxWithLid, CabinetWithDoor, CabinetWithDrawer };
enum class Moves { Light, Normal, Stiff };
enum class HingeSide { Right, Left };

struct HandleMeasures {
    double length = 0.05, height = 0.035;
    double barThickness = 0.01, endThickness = 0.008;
};
inline constexpr HandleMeasures kBarHandle;

struct OpenableForm {
    struct Block {
        Vec3 size;
        Pose at;
    };
    OpenableKind kind = OpenableKind::BoxWithLid;
    double wall = 0;
    Block frame;
    Block front;
    std::optional<Block> drawer;
    Pose handle;
    Pose hinge;
    bool slides = false;
    double highest = 0;
};

OpenableForm formOf(OpenableKind kind, Vec3 size, double wall, HingeSide side = HingeSide::Right);

Vec3 smallestSizeOf(OpenableKind kind, double wall);

Pose openedBy(const OpenableForm& form, double opened);

double volumeOf(const OpenableForm& form);

std::vector<Vec3> cornersOfFrame(const OpenableForm& form);
std::vector<Vec3> cornersOfMoving(const OpenableForm& form);

}
