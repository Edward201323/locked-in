#pragma once

#include <filesystem>
#include <optional>
#include <string>
#include <vector>

#include "../camera_lens.h"
#include "../math3d.h"

struct WristCamera {
    std::string name = "Plain view";
    std::string note = "60 degrees high, no lens, as wide as the window.";
    bool isExample = false;
    Vec3 eyeMetres{-0.0079, -0.070, 0.010};
    Vec3 lookAtMetres{-0.0079, -0.0002, -0.0981};
    Vec3 upInPicture{0, -1, 0};
    double verticalFovDegrees = 60;
    std::optional<CameraLens> lens;
};

struct WristCameras {
    std::vector<WristCamera> all{WristCamera{}};
    std::string trouble;

    int numberOf(const std::string& name) const;
};

bool readWristCamera(const std::filesystem::path& path, WristCamera& camera, std::string& error);
WristCameras readWristCameras(const std::filesystem::path& folder);
std::string chipWords(const WristCamera& camera, const std::string& wrist);
