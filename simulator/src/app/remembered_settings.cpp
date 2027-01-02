#include "remembered_settings.h"

#include <unistd.h>

#include <cerrno>
#include <fstream>
#include <iterator>
#include <system_error>

#include "../styles/style.h"

namespace fs = std::filesystem;

namespace {

struct NameOfSetting {
    const char* file;
    const char* inWords;
};
const NameOfSetting kNames[] = {{"picture_quality", "picture quality"}, {"blur", "blur of pictures"}, {"wrist_camera", "wrist camera"}};

const std::streamsize kMostBytes = 65536;

const char* const kLensWords[] = {"sharp", "f/8", "f/4"};

const NameOfSetting& nameOf(Setting setting) { return kNames[static_cast<int>(setting)]; }

std::optional<Lens> lensNamed(const std::string& word) {
    for (size_t i = 0; i < std::size(kLensWords); ++i) {
        if (word == kLensWords[i]) return static_cast<Lens>(i);
    }
    return std::nullopt;
}

}

std::string wordFor(Lens lens) { return kLensWords[static_cast<int>(lens)]; }

fs::path RememberedSettings::fileOf(Setting setting) const { return *folder_ / nameOf(setting).file; }

std::optional<std::string> RememberedSettings::read(Setting setting) const {
    if (!folder_) return std::nullopt;
    std::error_code failed;
    const bool isThere = fs::exists(fileOf(setting), failed);
    if (!isThere && !failed) return std::nullopt;
    std::string value(kMostBytes, '\0');
    std::ifstream in(fileOf(setting), std::ios::binary);
    in.read(value.data(), kMostBytes);
    value.resize(static_cast<size_t>(in.gcount()));
    if (!value.empty() && value.back() == '\n') value.pop_back();
    return value;
}

std::string RememberedSettings::keep(Setting setting, const std::string& value) const {
    if (!folder_) return "";
    std::error_code failed, ignored;
    fs::create_directories(*folder_, failed);
    if (failed) return failed.message();
    const fs::path unfinished = fileOf(setting).string() + "." + std::to_string(getpid()) + ".new";
    errno = 0;
    std::ofstream out(unfinished, std::ios::binary | std::ios::trunc);
    out << value << "\n";
    out.close();
    if (out) fs::rename(unfinished, fileOf(setting), failed);
    if (!out) failed = std::error_code(errno, std::generic_category());
    if (failed) fs::remove(unfinished, ignored);
    return failed ? failed.message() : "";
}

StartingLook startingLook(const Options& options, const WristCameras& cameras, const RememberedSettings& remembered) {
    StartingLook look{allStyles().front().name, Lens::Sharp, cameras.all.front(), ""};
    std::string unusable;
    const auto take = [&](Setting setting, const auto& use) {
        const std::optional<std::string> kept = remembered.read(setting);
        if (kept && !use(*kept)) unusable += (unusable.empty() ? "" : ", ") + std::string(nameOf(setting).inWords);
    };
    const auto useStyle = [&](const std::string& name) {
        if (findStyle(name)) look.style = name;
        return findStyle(name) != nullptr;
    };
    const auto useLens = [&](const std::string& word) {
        const std::optional<Lens> lens = lensNamed(word);
        look.lens = lens.value_or(look.lens);
        return lens.has_value();
    };
    const auto useCamera = [&](const std::string& name) {
        const int number = cameras.numberOf(name);
        if (number >= 0) look.wristCamera = cameras.all[number];
        return number >= 0;
    };
    if (options.style.empty()) take(Setting::PictureQuality, useStyle);
    else useStyle(options.style);
    take(Setting::Blur, useLens);
    if (options.wristCamera.empty()) take(Setting::WristCamera, useCamera);
    else useCamera(options.wristCamera);
    if (!unusable.empty()) look.trouble = "What was saved in Settings can't be used, so this is as usual: " + unusable + ".";
    return look;
}
