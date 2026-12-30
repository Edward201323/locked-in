#pragma once

#include <vector>

#include "math3d.h"

struct TableForm {
    struct Block {
        Vec3 size, middle;
    };
    Block top;
    std::vector<Block> stand;

    bool isOpenBelow() const { return !stand.empty(); }
    double undersideZ() const { return top.middle.z - top.size.z / 2; }
};

constexpr double kLowestOpenTableMetres = 0.40;

TableForm tableFormOf(Vec3 size);

double tableCornerRadiusMetres(Vec3 size);
double volumeOf(const TableForm& form);

double distanceFromTableOutline(Vec3 tableSize, double x, double y);

double depthInTop(const TableForm& form, Vec3 point);
double depthInStand(const TableForm& form, Vec3 point);
