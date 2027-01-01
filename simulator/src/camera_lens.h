#pragma once

#include <array>
#include <optional>
#include <string>

constexpr double kWidestLensDegrees = 80;

struct Slopes {
    double right, up;
};

struct PicturePoint {
    double x, y;
};

struct CameraLens {
    enum class Model { Pinhole, Fisheye };

    int width = 0, height = 0;
    Model model = Model::Pinhole;
    double focalX = 0, focalY = 0;
    double middleX = 0, middleY = 0;
    std::array<double, 4> bending{};
};

bool operator==(const CameraLens& a, const CameraLens& b);

std::string problemWith(const CameraLens& lens);
double cornerRadius(const CameraLens& lens);
double radiusAt(const CameraLens& lens, double slope);
double slopeAt(const CameraLens& lens, double radius);

Slopes slopesThrough(const CameraLens& lens, PicturePoint shareOfPicture);
std::optional<PicturePoint> shareOfPictureAt(const CameraLens& lens, Slopes slopes);
Slopes widestSlopes(const CameraLens& lens);
double verticalFovInMiddle(const CameraLens& lens);
