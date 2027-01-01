#include "wrist_camera.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdlib>
#include <initializer_list>
#include <set>
#include <system_error>

#include <tinyxml2.h>

namespace {

struct NamedNumber {
    const char* name;
    double* value;
};

bool readNumber(const char* text, double& value) {
    if (!text || !*text) return false;
    char* end = nullptr;
    value = std::strtod(text, &end);
    if (end == text) return false;
    while (std::isspace(static_cast<unsigned char>(*end))) ++end;
    return !*end && std::isfinite(value);
}

std::string whatIsNotKnown(const tinyxml2::XMLElement& root) {
    for (const tinyxml2::XMLAttribute* given = root.FirstAttribute(); given; given = given->Next()) {
        const std::string name = given->Name();
        if (name != "name" && name != "example") return name + " in <wrist_camera> is not known here";
    }
    std::set<std::string> seen;
    for (const tinyxml2::XMLElement* given = root.FirstChildElement(); given; given = given->NextSiblingElement()) {
        const std::string name = given->Name();
        if (name != "note" && name != "picture" && name != "lens" && name != "place" && name != "aperture" && name != "shutter" &&
            name != "exposure" && name != "noise") return "<" + name + "> is not known here";
        if (!seen.insert(name).second) return "<" + name + "> is there twice";
        if (given->FirstChildElement()) return std::string("<") + given->FirstChildElement()->Name() + "> in <" + name + "> is not known here";
        if (name == "note" && given->FirstAttribute()) return std::string(given->FirstAttribute()->Name()) + " in <note> is not known here";
    }
    return "";
}

std::string inSmallLetters(std::string text) {
    std::transform(text.begin(), text.end(), text.begin(), [](unsigned char letter) { return std::tolower(letter); });
    return text;
}

bool readNumbers(const tinyxml2::XMLElement* element, const char* what, std::initializer_list<NamedNumber> numbers,
                 std::initializer_list<const char*> otherNames, std::string& error) {
    if (!element) {
        error = std::string("<") + what + "> is missing";
        return false;
    }
    for (const NamedNumber& number : numbers) {
        if (readNumber(element->Attribute(number.name), *number.value)) continue;
        error = std::string(number.name) + " in <" + what + "> is missing or no number";
        return false;
    }
    for (const tinyxml2::XMLAttribute* given = element->FirstAttribute(); given; given = given->Next()) {
        const std::string name = given->Name();
        const bool isKnown =
            std::any_of(numbers.begin(), numbers.end(), [&](const NamedNumber& number) { return name == number.name; }) ||
            std::any_of(otherNames.begin(), otherNames.end(), [&](const char* other) { return name == other; });
        if (isKnown) continue;
        error = name + " in <" + what + "> is not known here";
        return false;
    }
    return true;
}

bool readLens(const tinyxml2::XMLElement& root, CameraLens& lens, std::string& error) {
    double width = 0, height = 0;
    if (!readNumbers(root.FirstChildElement("picture"), "picture", {{"width", &width}, {"height", &height}}, {}, error)) return false;
    const double kMostPixels = 20000;
    if (!(width >= 1 && height >= 1 && width <= kMostPixels && height <= kMostPixels)) {
        error = "the picture needs a width and a height in pixels";
        return false;
    }
    lens.width = static_cast<int>(width);
    lens.height = static_cast<int>(height);
    const tinyxml2::XMLElement* const element = root.FirstChildElement("lens");
    double centreX = 0, centreY = 0;
    if (!readNumbers(element, "lens",
                     {{"fx", &lens.focalX}, {"fy", &lens.focalY}, {"cx", &centreX}, {"cy", &centreY}, {"k1", &lens.bending[0]},
                      {"k2", &lens.bending[1]}, {"k3", &lens.bending[2]}, {"k4", &lens.bending[3]}},
                     {"model"}, error)) {
        return false;
    }
    const double kFromMiddleOfPixelToItsCorner = 0.5;
    lens.middleX = centreX + kFromMiddleOfPixelToItsCorner;
    lens.middleY = centreY + kFromMiddleOfPixelToItsCorner;
    const char* const model = element->Attribute("model");
    const std::string named = model ? model : "";
    if (named != "fisheye" && named != "pinhole") {
        error = "the model of the lens must be fisheye or pinhole";
        return false;
    }
    lens.model = named == "fisheye" ? CameraLens::Model::Fisheye : CameraLens::Model::Pinhole;
    const bool hasFisheyeNumber = lens.model == CameraLens::Model::Pinhole && lens.bending[3] != 0;
    error = hasFisheyeNumber ? "k4 must be 0 for pinhole" : problemWith(lens);
    return error.empty();
}

bool readBlur(const tinyxml2::XMLElement& root, CameraBlur& blur, std::string& error) {
    if (const tinyxml2::XMLElement* const aperture = root.FirstChildElement("aperture")) {
        double fNumber = 0, focalMillimetres = 0;
        if (!readNumbers(aperture, "aperture",
                         {{"f_number", &fNumber}, {"focal_length_mm", &focalMillimetres}, {"sharp_at_metres", &blur.sharpAtMetres}}, {}, error)) {
            return false;
        }
        const double kWidestMillimetres = 50, kNearestFocusMetres = 0.01, kFarthestFocusMetres = 1000;
        const double acrossMillimetres = focalMillimetres / fNumber;
        if (!(fNumber > 0 && focalMillimetres > 0 && acrossMillimetres <= kWidestMillimetres)) {
            error = "f_number and focal_length_mm must be above 0, for an opening of at most 50 mm";
            return false;
        }
        if (!(blur.sharpAtMetres >= kNearestFocusMetres && blur.sharpAtMetres <= kFarthestFocusMetres)) {
            error = "sharp_at_metres must be from 0.01 to 1000";
            return false;
        }
        blur.apertureRadiusMetres = acrossMillimetres / 2 / 1000;
    }
    if (const tinyxml2::XMLElement* const shutter = root.FirstChildElement("shutter")) {
        if (!readNumbers(shutter, "shutter", {{"open_seconds", &blur.shutterSeconds}}, {}, error)) return false;
        const double kShortestSeconds = 1e-6, kLongestSeconds = 1;
        if (blur.shutterSeconds >= kShortestSeconds && blur.shutterSeconds <= kLongestSeconds) return true;
        error = "open_seconds must be from 0.000001 to 1";
        return false;
    }
    return true;
}

bool isWithin(double value, double least, double most) { return value >= least && value <= most; }

bool readExposure(const tinyxml2::XMLElement& root, CameraExposure& exposure, std::string& error) {
    const tinyxml2::XMLElement* const element = root.FirstChildElement("exposure");
    if (!element) return true;
    const double kLeastTimes = 0.001, kMostTimes = 1000;
    const char* const given = element->Attribute("mode");
    const std::string mode = given ? given : "";
    if (mode == "fixed") {
        if (!readNumbers(element, "exposure", {{"times", &exposure.leastTimes}}, {"mode"}, error)) return false;
        exposure.mostTimes = exposure.leastTimes;
        if (isWithin(exposure.leastTimes, kLeastTimes, kMostTimes)) return true;
        error = "times in <exposure> must be from 0.001 to 1000";
        return false;
    }
    if (mode != "automatic") {
        error = "the mode of the exposure must be fixed or automatic";
        return false;
    }
    if (!readNumbers(element, "exposure",
                     {{"least_times", &exposure.leastTimes}, {"most_times", &exposure.mostTimes}, {"aims_at_grey", &exposure.aimsAtGrey},
                      {"settles_in_seconds", &exposure.settlesInSeconds}},
                     {"mode"}, error)) {
        return false;
    }
    if (!(exposure.leastTimes >= kLeastTimes && exposure.leastTimes < exposure.mostTimes && exposure.mostTimes <= kMostTimes)) {
        error = "least_times must be below most_times, both from 0.001 to 1000";
        return false;
    }
    if (!isWithin(exposure.aimsAtGrey, 1, 254)) {
        error = "aims_at_grey must be from 1 to 254";
        return false;
    }
    if (isWithin(exposure.settlesInSeconds, 0.01, 60)) return true;
    error = "settles_in_seconds must be from 0.01 to 60";
    return false;
}

bool readNoise(const tinyxml2::XMLElement& root, CameraNoise& noise, std::string& error) {
    const tinyxml2::XMLElement* const element = root.FirstChildElement("noise");
    if (!element) return true;
    double seed = 0;
    if (!readNumbers(element, "noise",
                     {{"electrons_at_white", &noise.electronsAtWhite}, {"own_electrons", &noise.ownElectrons}, {"gain", &noise.gain}, {"seed", &seed}},
                     {}, error)) {
        return false;
    }
    if (!isWithin(noise.electronsAtWhite, 100, 1e6) || !isWithin(noise.ownElectrons, 0, 1000) || !isWithin(noise.gain, 1, 1000)) {
        error = "<noise> needs electrons_at_white from 100 to 1000000, own_electrons from 0 to 1000 and gain from 1 to 1000";
        return false;
    }
    if (!isWithin(seed, 0, 1e9) || seed != std::floor(seed)) {
        error = "the seed of the noise must be a whole number from 0 to 1000000000";
        return false;
    }
    noise.seed = static_cast<uint32_t>(seed);
    return true;
}

bool readPlace(const tinyxml2::XMLElement& root, WristCamera& camera, std::string& error) {
    Vec3 &eye = camera.eyeMetres, &lookAt = camera.lookAtMetres, &up = camera.upInPicture;
    if (!readNumbers(root.FirstChildElement("place"), "place",
                     {{"x", &eye.x}, {"y", &eye.y}, {"z", &eye.z}, {"look_x", &lookAt.x}, {"look_y", &lookAt.y}, {"look_z", &lookAt.z},
                      {"up_x", &up.x}, {"up_y", &up.y}, {"up_z", &up.z}},
                     {}, error)) {
        return false;
    }
    const Vec3 ahead = lookAt - eye;
    if (length(cross(ahead, up)) > 1e-3 * length(ahead) * length(up)) return true;
    error = "the camera must look at another point than its own, and not along its up";
    return false;
}

}

bool readWristCamera(const std::filesystem::path& path, WristCamera& camera, std::string& error) {
    tinyxml2::XMLDocument document;
    if (document.LoadFile(path.string().c_str()) != tinyxml2::XML_SUCCESS) {
        error = "it cannot be read";
        return false;
    }
    const tinyxml2::XMLElement* const root = document.FirstChildElement("wrist_camera");
    const char* const name = root ? root->Attribute("name") : nullptr;
    if (!name || !*name) {
        error = "it needs <wrist_camera name=\"...\">";
        return false;
    }
    error = whatIsNotKnown(*root);
    if (!error.empty()) return false;
    WristCamera read;
    read.name = name;
    const char* const isExample = root->Attribute("example");
    const std::string example = isExample ? isExample : "";
    if (example != "yes" && example != "no") {
        error = "example must be yes or no";
        return false;
    }
    read.isExample = example == "yes";
    const tinyxml2::XMLElement* const note = root->FirstChildElement("note");
    read.note = note && note->GetText() ? note->GetText() : "";
    CameraLens lens;
    if (!readLens(*root, lens, error) || !readBlur(*root, lens.blur, error) || !readExposure(*root, lens.exposure, error) ||
        !readNoise(*root, lens.noise, error) || !readPlace(*root, read, error)) return false;
    read.lens = lens;
    read.verticalFovDegrees = verticalFovInMiddle(lens) / kRadiansPerDegree;
    camera = read;
    return true;
}

int WristCameras::numberOf(const std::string& name) const {
    const auto found = std::find_if(all.begin(), all.end(), [&](const WristCamera& camera) { return camera.name == name; });
    return found == all.end() ? -1 : static_cast<int>(found - all.begin());
}

WristCameras readWristCameras(const std::filesystem::path& folder) {
    WristCameras cameras;
    std::vector<std::filesystem::path> files;
    std::error_code ignored;
    for (std::filesystem::directory_iterator entry(folder, ignored), end; !ignored && entry != end; entry.increment(ignored)) {
        if (inSmallLetters(entry->path().extension().string()) == ".xml") files.push_back(entry->path());
    }
    std::sort(files.begin(), files.end());
    for (const std::filesystem::path& file : files) {
        WristCamera camera;
        std::string error;
        const bool isRead = readWristCamera(file, camera, error);
        if (isRead && cameras.numberOf(camera.name) >= 0) error = "another camera is called " + camera.name;
        if (error.empty()) {
            cameras.all.push_back(camera);
        } else if (cameras.trouble.empty()) {
            cameras.trouble = file.filename().string() + " is left out: " + error + ".";
        }
    }
    return cameras;
}

std::string chipWords(const WristCamera& camera, const std::string& wrist) {
    if (!camera.lens) return wrist;
    return wrist + (camera.isExample ? ", example camera" : ", " + camera.name);
}
