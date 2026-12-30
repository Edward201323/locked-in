#pragma once

#include "rigid.h"

namespace physics {

enum class ControlKind { Button, Switch, Knob };

struct ControlRange {
    double least = 0, common = 0, most = 0;
};
ControlRange sizesOf(ControlKind kind);
ControlRange resistancesOf(ControlKind kind);

struct ControlForm {
    struct Block {
        Vec3 size;
        Pose at;
    };
    ControlKind kind = ControlKind::Button;
    Block base;
    Block moving;
    Pose touch;
    Pose hinge;
    bool slides = false;
    double lowest = 0, highest = 0;
    double turnsOnAbove = 0;
    double lever = 0;
};

ControlForm formOf(ControlKind kind, double size);

Pose movingAt(const ControlForm& form, double angle);

bool isOn(const ControlForm& form, double angle);
double shareOf(const ControlForm& form, double angle);
double angleAt(const ControlForm& form, double share);

}
