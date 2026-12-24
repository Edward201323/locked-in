#pragma once

#include <vector>

#include "math3d.h"
#include "stl.h"

enum class Role {
    Ground,
    Platform,
    Printed,
    Servo,
    Marker,
    Object,  // anything that is not part of the arm; drawn with its own material
};

struct Material {
    Vec3 color{0.7, 0.7, 0.7};
    double roughness = 0.5;
    double metallic = 0;
};

struct DrawItem {
    int mesh = 0;
    Mat4 model;
    Material material;
    Role role = Role::Printed;
};

struct Scene {
    Vec3 eye, target;
    double verticalFov = 0.6;
    Vec3 shadowCenter;
    double shadowRadius = 1;
    bool tableGrid = false;  // lines every 10 cm on the table, for the styles that can draw them
};

struct SceneMesh {
    unsigned int vertexArray = 0, vertexBuffer = 0;
    int vertexCount = 0;
    Mesh shape;
};
