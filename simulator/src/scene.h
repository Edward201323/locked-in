#pragma once

#include <memory>

#include "math3d.h"

enum class Role {
    Platform,
    Printed,
    Servo,
    Marker,
    Object,
};

constexpr double kTableCornerRadiusMetres = 0.03;

struct Material {
    Vec3 color{0.7, 0.7, 0.7};
    double roughness = 0.5;
    double metallic = 0;
};

using MeshHandle = std::shared_ptr<const int>;

struct DrawItem {
    int meshIndex = 0;
    Mat4 model;
    Material material;
    Role role = Role::Printed;
    MeshHandle handleIfAny;
    int partId = 0;  // Of a part on the Build page. What is always there has none.
};

struct SceneView {
    Vec3 eye, target;
    double verticalFovRadians = 0.6;
    bool tableGrid = false;
};
