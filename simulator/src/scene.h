#pragma once

#include <memory>
#include <optional>

#include "camera_lens.h"
#include "math3d.h"

enum class Role {
    Platform,
    TableStand,
    Printed,
    Servo,
    Marker,
    Object,
};

constexpr double kTableCornerRadiusMetres = 0.03;
constexpr double kTableEdgeRadiusMetres = 0.004;

enum class Pattern { None, WoodGrain, Brushed, Oak, Linoleum, PrintLines, Cable, Paper, SharpenedWood };

struct GridLines {
    enum class On { Nothing, Top, AllFaces };
    On on = On::Nothing;
    Vec3 crossing{};
    Vec3 half{};
};

namespace drawing {
struct PadPicture;
}

struct Material {
    Vec3 color{0.7, 0.7, 0.7};
    double roughness = 0.5;
    double metallic = 0;
    Pattern pattern = Pattern::None;
    Vec3 patternAlong{};
    GridLines grid{};
    std::shared_ptr<const drawing::PadPicture> drawn{};
};

using MeshHandle = std::shared_ptr<const int>;

struct DrawItem {
    int meshIndex = 0;
    Mat4 model;
    Material material;
    Role role = Role::Printed;
    MeshHandle handleIfAny;
    int partId = 0;
    std::optional<Vec3> paint = std::nullopt;
};

struct SceneView {
    Vec3 eye, target;
    double verticalFovRadians = 0.6;
    int lightRigIndex = 0;
    Vec3 up{0, 0, 1};
    std::optional<Vec3> lampAt = std::nullopt;
    std::optional<CameraLens> lens = std::nullopt;
    double worldSeconds = 0;
    double cameraSeconds = 0;
    unsigned cameraNumber = 0;
    bool timeShows = false;
};
