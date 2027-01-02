#pragma once

#include <filesystem>
#include <optional>
#include <string>

#include "captures.h"
#include "options.h"
#include "wrist_camera.h"

enum class Setting { PictureQuality, Blur, WristCamera };

class RememberedSettings {
public:
    explicit RememberedSettings(std::optional<std::filesystem::path> folder) : folder_(std::move(folder)) {}

    std::optional<std::string> read(Setting setting) const;
    std::string keep(Setting setting, const std::string& value) const;

private:
    std::filesystem::path fileOf(Setting setting) const;

    const std::optional<std::filesystem::path> folder_;
};

std::string wordFor(Lens lens);

struct StartingLook {
    std::string style;
    Lens lens = Lens::Sharp;
    WristCamera wristCamera;
    std::string trouble;
};
StartingLook startingLook(const Options& options, const WristCameras& cameras, const RememberedSettings& remembered);
