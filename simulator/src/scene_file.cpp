#include "scene_file.h"

#include <cerrno>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <map>
#include <set>
#include <system_error>
#include <vector>

#include <tinyxml2.h>

#include "part_file.h"

namespace {

const int kVersion = 1;
const char* const kSceneFile = "scene.xml";
const char* const kMeshFileStart = "part-";
const char* const kMeshFileEnd = ".stl";
const size_t kMostBytesInSceneFile = 1000000;
const size_t kLongestName = 60;
const char* const kShapeNames[] = {"box", "ball", "cylinder", "stl"};

const char* nameOf(PartShape shape) {
    return kShapeNames[static_cast<int>(shape)];
}

using MeshFileNames = std::map<const ReadyMesh*, std::string>;

std::string meshFileNameFor(const std::string& data) {
    char hash[24];
    std::snprintf(hash, sizeof hash, "%016llx", static_cast<unsigned long long>(fingerprint(data.data(), data.size())));
    return kMeshFileStart + std::string(hash) + kMeshFileEnd;
}

bool replaceFile(const std::filesystem::path& path, const std::string& data, std::string& error) {
    const std::filesystem::path unfinished = path.string() + ".unfinished";
    errno = 0;
    std::ofstream file(unfinished, std::ios::binary | std::ios::trunc);
    file.write(data.data(), static_cast<std::streamsize>(data.size()));
    file.close();
    std::error_code failed;
    if (!file) {
        error = std::strerror(errno);
        std::filesystem::remove(unfinished, failed);
        return false;
    }
    std::filesystem::rename(unfinished, path, failed);
    if (failed) error = failed.message();
    return !failed;
}

void setVector(tinyxml2::XMLElement* element, const char* const names[3], Vec3 values) {
    element->SetAttribute(names[0], values.x);
    element->SetAttribute(names[1], values.y);
    element->SetAttribute(names[2], values.z);
}

const char* const kSizeNames[3] = {"width", "depth", "height"};
const char* const kTurnNames[3] = {"turn_x", "turn_y", "turn_z"};
const char* const kEyeNames[3] = {"x", "y", "z"};

void addPart(tinyxml2::XMLElement* scene, const Part& part, const MeshFileNames& meshFiles) {
    tinyxml2::XMLElement* const element = scene->InsertNewChildElement("part");
    element->SetAttribute("name", part.name.c_str());
    element->SetAttribute("shape", nameOf(part.shape));
    if (part.stl) element->SetAttribute("file", meshFiles.at(part.stl.get()).c_str());
    setVector(element, kSizeNames, part.sizeMetres);
    element->SetAttribute("keep_proportions", part.keepsProportions);
    element->SetAttribute("x", part.xMetres);
    element->SetAttribute("y", part.yMetres);
    element->SetAttribute("lift", part.liftMetres);
    setVector(element, kTurnNames, part.turnDegrees);
    element->SetAttribute("hue", part.color.hue);
    element->SetAttribute("strength", part.color.strength);
    element->SetAttribute("brightness", part.color.brightness);
}

std::string textOf(const SavedScene& saved, const MeshFileNames& meshFiles) {
    tinyxml2::XMLDocument document;
    document.InsertEndChild(document.NewComment(
        " A scene of the SO-101 simulator. Lengths are in metres, turns in degrees, colours from 0 to 1. "));
    tinyxml2::XMLElement* const scene = document.NewElement("scene");
    document.InsertEndChild(scene);
    scene->SetAttribute("version", kVersion);

    const Table& table = saved.layout.table;
    tinyxml2::XMLElement* const tableElement = scene->InsertNewChildElement("table");
    setVector(tableElement, kSizeNames, {table.widthMetres, table.depthMetres, table.heightMetres});
    tableElement->SetAttribute("x", table.centreXMetres);
    tableElement->SetAttribute("y", table.centreYMetres);

    const CameraPose& camera = saved.view.camera;
    tinyxml2::XMLElement* const view = scene->InsertNewChildElement("view");
    setVector(view, kEyeNames, camera.eye);
    view->SetAttribute("heading", camera.headingRadians / kRadiansPerDegree);
    view->SetAttribute("pitch", camera.pitchRadians / kRadiansPerDegree);
    view->SetAttribute("table_grid", saved.view.tableGrid);

    for (const Part& part : saved.layout.parts) addPart(scene, part, meshFiles);
    tinyxml2::XMLPrinter printer;
    document.Print(&printer);
    return printer.CStr();
}

void removeMeshFilesNoLongerUsed(const std::filesystem::path& folder, const MeshFileNames& meshFiles) {
    std::set<std::string> used;
    for (const auto& [mesh, name] : meshFiles) used.insert(name);
    const size_t length = meshFileNameFor("").size();
    std::error_code ignored;
    std::vector<std::filesystem::path> unused;
    for (const auto& entry : std::filesystem::directory_iterator(folder, ignored)) {
        const std::string name = entry.path().filename().string();
        const bool isOurs = name.size() == length && name.rfind(kMeshFileStart, 0) == 0 &&
                            entry.path().extension() == kMeshFileEnd;
        if (isOurs && used.count(name) == 0) unused.push_back(entry.path());
    }
    for (const std::filesystem::path& path : unused) std::filesystem::remove(path, ignored);
}

// Reads the attributes of one element. After the first one that is missing or wrong, `trouble` says which.
class Attributes {
public:
    Attributes(const tinyxml2::XMLElement& element, std::string whose, std::string& trouble)
        : element_(element), whose_(std::move(whose)), trouble_(trouble) {}

    double number(const char* name, Range range) {
        double value = 0;
        const bool isNumber = element_.QueryDoubleAttribute(name, &value) == tinyxml2::XML_SUCCESS;
        if (!isNumber || !std::isfinite(value) || !range.holds(value)) complain(name);
        return value;
    }

    bool flag(const char* name) {
        bool value = false;
        if (element_.QueryBoolAttribute(name, &value) != tinyxml2::XML_SUCCESS) complain(name);
        return value;
    }

    std::string text(const char* name) {
        const char* const value = element_.Attribute(name);
        if (value) return value;
        complain(name);
        return "";
    }

    Vec3 vector(const char* const names[3], Range range) {
        const double x = number(names[0], range);
        const double y = number(names[1], range);
        return {x, y, number(names[2], range)};
    }

    void complain(const char* name) {
        if (trouble_.empty()) trouble_ = "the " + std::string(name) + " of " + whose_ + " is missing or wrong.";
    }

private:
    const tinyxml2::XMLElement& element_;
    const std::string whose_;
    std::string& trouble_;
};

const Range kAnyTurn{-360, 360};
const Range kAnySide{0, kPartSideMetres.high * 1.0001};  // A part as big as allowed can be a rounding error bigger.
const Range kUnit{0, 1};

std::string shownNameOf(const std::string& name, size_t number) {
    std::string shown;
    for (const char c : name.substr(0, kLongestName)) {
        if (c >= ' ' && c <= '~') shown += c;
    }
    return shown.empty() ? "part-" + std::to_string(number) : shown;
}

bool isPlainMeshFileName(const std::string& name) {
    const bool leavesTheFolder = name.find('/') != std::string::npos || name.find('\\') != std::string::npos;
    return !name.empty() && name[0] != '.' && !leavesTheFolder;
}

Part partFrom(const tinyxml2::XMLElement& element, size_t number, std::string& file, std::string& trouble) {
    // Wider than what the menu lets one pick, as the table can be made smaller after a part was put far out.
    const Range kPlace{-5, 5};
    Part part;
    const char* const name = element.Attribute("name");
    part.name = shownNameOf(name ? name : "", number);
    Attributes attributes(element, part.name, trouble);
    const std::string shape = attributes.text("shape");
    bool isKnown = false;
    for (const PartShape known : {PartShape::Box, PartShape::Ball, PartShape::Cylinder, PartShape::Stl}) {
        if (shape != nameOf(known)) continue;
        part.shape = known;
        isKnown = true;
    }
    if (!isKnown) attributes.complain("shape");
    if (part.shape == PartShape::Stl) file = attributes.text("file");
    if (part.shape == PartShape::Stl && !isPlainMeshFileName(file)) attributes.complain("file");
    part.sizeMetres = attributes.vector(kSizeNames, kAnySide);
    part.keepsProportions = attributes.flag("keep_proportions");
    part.xMetres = attributes.number("x", kPlace);
    part.yMetres = attributes.number("y", kPlace);
    part.liftMetres = attributes.number("lift", kPartLiftMetres);
    part.turnDegrees = attributes.vector(kTurnNames, kAnyTurn);
    part.color = {attributes.number("hue", kUnit), attributes.number("strength", kUnit),
                  attributes.number("brightness", kUnit)};
    return part;
}

bool sidesFit(const Part& part) {
    const double sides[3] = {part.sizeMetres.x, part.sizeMetres.y, part.sizeMetres.z};
    for (int axis = 0; axis < 3; ++axis) {
        if (isFlatAlong(part, axis) != (sides[axis] == 0)) return false;
    }
    return true;
}

Table tableFrom(const tinyxml2::XMLElement& element, const Footprint& armBase, std::string& trouble) {
    const Range kAnywhere{-100, 100};
    Attributes attributes(element, "the table", trouble);
    const Vec3 size = attributes.vector(kSizeNames, kAnywhere);
    const Table table{size.x, size.y, size.z, attributes.number("x", kAnywhere), attributes.number("y", kAnywhere)};
    if (trouble.empty() && !tableRangesFor(table, armBase).hold(table)) {
        trouble = "the size or the place of the table is wrong. It has to be under the arm.";
    }
    return table;
}

SavedView viewFrom(const tinyxml2::XMLElement& element, std::string& trouble) {
    const Range kHoweverFar{-1e6, 1e6};
    Attributes attributes(element, "the view", trouble);
    SavedView view;
    view.camera.eye = attributes.vector(kEyeNames, kHoweverFar);
    view.camera.headingRadians = attributes.number("heading", kHoweverFar) * kRadiansPerDegree;
    view.camera.pitchRadians = attributes.number("pitch", {-90, 90}) * kRadiansPerDegree;
    view.tableGrid = attributes.flag("table_grid");
    return view;
}

bool readParts(const tinyxml2::XMLElement& scene, const std::filesystem::path& folder, int firstId,
               const std::atomic<bool>& cancelled, SceneLayout& layout, std::string& trouble) {
    std::map<std::string, std::shared_ptr<const ReadyMesh>> meshOfFile;
    for (const tinyxml2::XMLElement* element = scene.FirstChildElement("part"); element;
         element = element->NextSiblingElement("part")) {
        const size_t count = layout.parts.size();
        if (count == kMostPartsInScene) {
            trouble = "it has more than " + std::to_string(kMostPartsInScene) + " parts.";
            return false;
        }
        std::string file;
        Part part = partFrom(*element, count + 1, file, trouble);
        if (!trouble.empty()) return false;
        if (part.shape == PartShape::Stl) {
            std::shared_ptr<const ReadyMesh>& mesh = meshOfFile[file];
            PartFile read;
            if (!mesh && !readPartFile(folder / file, StlUnits::Metres, cancelled, read, trouble)) return false;
            if (!mesh) mesh = read.mesh;
            part.stl = mesh;
        }
        if (!sidesFit(part)) {
            trouble = "the size of " + part.name + " is wrong.";
            return false;
        }
        part.id = firstId + static_cast<int>(count);
        layout.parts.push_back(part);
        if (trianglesInFilesOf(layout) > kMostTrianglesInScene) {
            trouble = "its STL files are too big together.";
            return false;
        }
    }
    return true;
}

bool readScene(const tinyxml2::XMLElement& scene, const std::filesystem::path& folder, const Footprint& armBase,
               int firstId, const std::atomic<bool>& cancelled, SavedScene& saved, std::string& trouble) {
    const int version = scene.IntAttribute("version", 0);
    if (version > kVersion) {
        trouble = "it was saved by a newer version of the simulator.";
        return false;
    }
    const tinyxml2::XMLElement* const table = scene.FirstChildElement("table");
    const tinyxml2::XMLElement* const view = scene.FirstChildElement("view");
    if (version < 1 || !table || !view) {
        trouble = "its scene.xml is not a scene of the simulator.";
        return false;
    }
    saved.layout.table = tableFrom(*table, armBase, trouble);
    saved.view = viewFrom(*view, trouble);
    return trouble.empty() && readParts(scene, folder, firstId, cancelled, saved.layout, trouble);
}

}

size_t trianglesInFilesOf(const SceneLayout& layout) {
    std::set<const ReadyMesh*> counted;
    size_t triangles = 0;
    for (const Part& part : layout.parts) {
        if (part.stl && counted.insert(part.stl.get()).second) triangles += part.stl->mesh.triangleCount();
    }
    return triangles;
}

bool isScene(const std::filesystem::path& folder) {
    std::error_code ignored;
    return std::filesystem::is_regular_file(folder / kSceneFile, ignored);
}

bool saveScene(const std::filesystem::path& folder, const SavedScene& scene, std::string& error) {
    const auto fail = [&](const std::string& why) {
        error = "Could not save " + folder.filename().string() + ": " + why + ".";
        return false;
    };
    std::error_code failed;
    std::filesystem::create_directories(folder, failed);
    if (failed) return fail(failed.message());

    std::string why;
    MeshFileNames meshFiles;
    for (const Part& part : scene.layout.parts) {
        if (!part.stl || meshFiles.count(part.stl.get()) != 0) continue;
        const std::string data = binaryStlOf(part.stl->mesh, "SO-101 simulator, in metres");
        const std::string name = meshFileNameFor(data);
        if (!replaceFile(folder / name, data, why)) return fail(why);
        meshFiles[part.stl.get()] = name;
    }
    if (!replaceFile(folder / kSceneFile, textOf(scene, meshFiles), why)) return fail(why);
    removeMeshFilesNoLongerUsed(folder, meshFiles);
    return true;
}

bool openScene(const std::filesystem::path& folder, const Footprint& armBase, int firstId,
               const std::atomic<bool>& cancelled, SavedScene& scene, std::string& error) {
    const auto fail = [&](const std::string& why) {
        error = "Could not open " + folder.filename().string() + ": " + why;
        return false;
    };
    const std::filesystem::path path = folder / kSceneFile;
    std::error_code failed;
    const size_t bytes = static_cast<size_t>(std::filesystem::file_size(path, failed));
    if (failed) return fail("its scene.xml is missing.");
    if (bytes > kMostBytesInSceneFile) return fail("its scene.xml is too big to be a scene of the simulator.");

    std::ifstream file(path, std::ios::binary);
    std::string text(bytes, '\0');
    file.read(&text[0], static_cast<std::streamsize>(bytes));
    text.resize(static_cast<size_t>(file.gcount()));
    tinyxml2::XMLDocument document;
    const bool isXml = document.Parse(text.data(), text.size()) == tinyxml2::XML_SUCCESS;
    const tinyxml2::XMLElement* const root = isXml ? document.FirstChildElement("scene") : nullptr;
    if (!root) return fail("its scene.xml is damaged.");

    std::string trouble;
    SavedScene opened;
    if (!readScene(*root, folder, armBase, firstId, cancelled, opened, trouble)) return fail(trouble);
    scene = std::move(opened);
    return true;
}
