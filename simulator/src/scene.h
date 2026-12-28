#pragma once

#include <memory>
#include <optional>

#include "math3d.h"

enum class Role {
    Platform,    // The top of the table that stands on the floor, and last of all the room, which has a size and no triangles.
    TableStand,  // The legs under that top and their frame. They are there only if the table is open below.
    Printed,
    Servo,
    Marker,
    Object,
};

constexpr double kTableCornerRadiusMetres = 0.03;
constexpr double kTableEdgeRadiusMetres = 0.004;  // Of the top of one that is open below.

// Worked out at each point of a thing from where the point is in it, so it goes through and moves with the thing.
enum class Pattern { None, WoodGrain, Brushed, Oak, Linoleum };

struct GridLines {
    enum class On { Nothing, Top, AllFaces };
    On on = On::Nothing;
    Vec3 crossing{};
    Vec3 half{};
};

struct Material {
    Vec3 color{0.7, 0.7, 0.7};
    double roughness = 0.5;
    double metallic = 0;
    Pattern pattern = Pattern::None;
    Vec3 patternAlong{};  // The axis of the mesh along which the grain or the scratches run.
    GridLines grid{};
};

using MeshHandle = std::shared_ptr<const int>;

struct DrawItem {
    int meshIndex = 0;
    Mat4 model;
    Material material;
    Role role = Role::Printed;
    MeshHandle handleIfAny;
    int partId = 0;  // Of a part on the Build page. What is always there has none.
    std::optional<Vec3> paint = std::nullopt;
};

struct SceneView {
    Vec3 eye, target;
    double verticalFovRadians = 0.6;
    int lightRig = 0;  // Its row in studio::lightRigs().
    Vec3 up{0, 0, 1};  // What stands upright in the picture.
    std::optional<Vec3> lampAt = std::nullopt;
};
