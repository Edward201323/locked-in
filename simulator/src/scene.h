#pragma once

#include <vector>

#include "math3d.h"
#include "stl.h"

enum class Role {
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
    Material material;  // of an object or the marker. What the arm and the table are made of is for the style to say
    Role role = Role::Printed;
};

struct Scene {
    Vec3 eye, target;
    double verticalFov = 0.6;
    bool tableGrid = false;  // lines every 10 cm on the table
};

struct SceneMesh {
    Mesh shape;
};
