#include "scene_file.h"

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <iterator>
#include <map>
#include <optional>
#include <set>
#include <sstream>
#include <system_error>
#include <vector>

#include <fcntl.h>
#include <tinyxml2.h>
#include <unistd.h>

#include "control_part.h"
#include "openable_part.h"
#include "part_file.h"

namespace {
const int kVersion = 3;
const int kFirstVersionWithMaterials = 3;
const PartMaterial& kTableMaterialBeforeFilesNamedIt = kTableTop;
const char* const kMeshFileStart = "part-";
const char* const kMeshFileEnd = ".stl";
const size_t kMostBytesInSceneFile = 1000000;
const size_t kLongestName = 60;
const char* const kShapeNames[] = {"box", "ball", "cylinder", "cup", "bin", "box_with_lid", "cabinet_with_door", "cabinet_with_drawer",
                                   "button", "switch", "knob", "stl", "table", "so101", "pad", "pencil"};
const char* const kMovesNames[] = {"light", "normal", "stiff"};
const char* const kJobNames[] = {"hold_still", "sliders", "recording"};
const char* const kHingeSideNames[] = {"right", "left"};

const char* nameOf(PartShape shape) {
    return kShapeNames[static_cast<int>(shape)];
}

const char* nameOf(const MaterialLook& look) {
    const auto found = std::find_if(std::begin(kPartMaterials), std::end(kPartMaterials),
                                    [&](const PartMaterial& material) { return material.look == look; });
    return found != std::end(kPartMaterials) ? found->name : kPlastic.name;
}

using MeshFileNames = std::map<const ReadyMesh*, std::string>;

std::string meshFileNameFor(const std::string& data) {
    char hash[24];
    std::snprintf(hash, sizeof hash, "%016llx", static_cast<unsigned long long>(fingerprint(data.data(), data.size())));
    return kMeshFileStart + std::string(hash) + kMeshFileEnd;
}

// Without this, a power cut could leave the new name without its content.
void flushBeforeLaterWrites(const std::filesystem::path& path) {
    const int file = open(path.c_str(), O_RDONLY);
    if (file < 0) return;
    fcntl(file, F_BARRIERFSYNC);
    close(file);
}

bool replaceFile(const std::filesystem::path& path, const std::string& data, std::string& error) {
    const std::filesystem::path unfinished = path.string() + kUnfinishedEnd;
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
    flushBeforeLaterWrites(unfinished);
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

std::string textOf(const std::vector<double>& joints) {
    std::string text;
    for (const double joint : joints) {
        char number[32];
        std::snprintf(number, sizeof number, "%s%.17g", text.empty() ? "" : " ", joint);
        text += number;
    }
    return text;
}

void addColor(tinyxml2::XMLElement* element, const Part& part) {
    element->SetAttribute("painted", part.isPainted);
    element->SetAttribute("hue", part.color.hue);
    element->SetAttribute("strength", part.color.strength);
    element->SetAttribute("brightness", part.color.brightness);
}

void addOpening(tinyxml2::XMLElement* element, const Part& part) {
    const Opening& opening = part.opening;
    element->SetAttribute("opening", opening.share);
    element->SetAttribute("opening_hue", opening.color.hue);
    element->SetAttribute("opening_strength", opening.color.strength);
    element->SetAttribute("opening_brightness", opening.color.brightness);
    element->SetAttribute("moves", kMovesNames[static_cast<int>(opening.moves)]);
    if (part.shape == PartShape::CabinetWithDoor) {
        element->SetAttribute("hinge", kHingeSideNames[static_cast<int>(opening.hingeSide)]);
    }
}

void addControl(tinyxml2::XMLElement* element, const Part& part) {
    element->SetAttribute("set_to", part.opening.share);
    element->SetAttribute("resistance", part.resistance);
    element->SetAttribute("moving_hue", part.opening.color.hue);
    element->SetAttribute("moving_strength", part.opening.color.strength);
    element->SetAttribute("moving_brightness", part.opening.color.brightness);
}

void addPart(tinyxml2::XMLElement* scene, const Part& part, const MeshFileNames& meshFiles) {
    tinyxml2::XMLElement* const element = scene->InsertNewChildElement("part");
    element->SetAttribute("name", part.name.c_str());
    element->SetAttribute("shape", nameOf(part.shape));
    element->SetAttribute("x", part.xMetres);
    element->SetAttribute("y", part.yMetres);
    element->SetAttribute("up", part.upMetres);
    setVector(element, kTurnNames, part.turnDegrees);
    if (part.shape == PartShape::Robot) {
        element->SetAttribute("follows_arm", part.followsArm);
        if (!part.followsArm || !part.joints.empty()) element->SetAttribute("joints", textOf(part.joints).c_str());
        if (!part.motorGoals.empty()) element->SetAttribute("motor_goals", textOf(part.motorGoals).c_str());
        element->SetAttribute("joints_by", wordFor(part.jointsMadeBy));
        element->SetAttribute("anchored", part.isAnchored);
        if (part.job.kind != ArmJob::Kind::HoldStill) element->SetAttribute("job", kJobNames[static_cast<int>(part.job.kind)]);
        if (part.job.kind == ArmJob::Kind::Recording) element->SetAttribute("recording", part.job.recording.c_str());
        if (part.job.loops) element->SetAttribute("loop", true);
        if (part.job.asRealArm) element->SetAttribute("as_real_arm", true);
        if (part.hasCables) element->SetAttribute("cables", true);
        addColor(element, part);
        return;
    }
    if (part.stl) element->SetAttribute("file", meshFiles.at(part.stl.get()).c_str());
    setVector(element, kSizeNames, part.sizeMetres);
    element->SetAttribute("keep_proportions", part.keepsProportions);
    addColor(element, part);
    element->SetAttribute("grid", part.hasGrid);
    element->SetAttribute("anchored", part.isAnchored);
    element->SetAttribute("density", part.densityKgPerM3);
    element->SetAttribute("friction", part.friction);
    element->SetAttribute("bounce", part.bounce);
    element->SetAttribute("look", nameOf(part.look));
    if (part.shape == PartShape::Table && part.look == kPlastic.look) element->SetAttribute("print_lines", true);
    if (isOpenable(part)) addOpening(element, part);
    if (isControl(part)) addControl(element, part);
}

std::string textOf(const SavedScene& saved, const MeshFileNames& meshFiles) {
    tinyxml2::XMLDocument document;
    document.InsertEndChild(document.NewComment(
        " A scene of the SO-101 simulator. Lengths are in metres, turns in degrees, densities in kg/m3, colours from 0 to 1. "));
    tinyxml2::XMLElement* const scene = document.NewElement("scene");
    document.InsertEndChild(scene);
    scene->SetAttribute("version", kVersion);

    scene->SetAttribute("floor", saved.layout.floorZ);
    scene->SetAttribute("gravity", saved.layout.gravityMetresPerSecond2);

    const CameraPose& camera = saved.view.camera;
    tinyxml2::XMLElement* const view = scene->InsertNewChildElement("view");
    setVector(view, kEyeNames, camera.eye);
    view->SetAttribute("heading", camera.headingRadians / kRadiansPerDegree);
    view->SetAttribute("pitch", camera.pitchRadians / kRadiansPerDegree);
    view->SetAttribute("table_grid", hasGridOnFirstTable(saved.layout));
    if (saved.view.light) view->SetAttribute("light", saved.view.light->c_str());
    if (saved.view.timeSpeed) view->SetAttribute("time_speed", *saved.view.timeSpeed);

    if (saved.layout.lampAt) setVector(scene->InsertNewChildElement("lamp"), kEyeNames, *saved.layout.lampAt);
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

class Attributes {
public:
    Attributes(const tinyxml2::XMLElement& element, std::string whose, std::string& firstTrouble)
        : element_(element), whose_(std::move(whose)), firstTrouble_(firstTrouble) {}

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

    template <typename Choice, size_t count>
    Choice oneOf(const char* name, const char* const (&choices)[count]) {
        const std::string value = text(name);
        const auto found = std::find(std::begin(choices), std::end(choices), value);
        if (found != std::end(choices)) return static_cast<Choice>(found - std::begin(choices));
        complain(name);
        return {};
    }

    Vec3 vector(const char* const names[3], Range range) {
        const double x = number(names[0], range);
        const double y = number(names[1], range);
        return {x, y, number(names[2], range)};
    }

    void complain(const char* name) {
        if (firstTrouble_.empty()) firstTrouble_ = "the " + std::string(name) + " of " + whose_ + " is missing or wrong.";
    }

private:
    const tinyxml2::XMLElement& element_;
    const std::string whose_;
    std::string& firstTrouble_;
};

const double kRoundingSlack = 1.0001;
const Range kAnySide{0, kPartSideMetres.high * kRoundingSlack};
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

struct Reading {
    int version;
    const std::filesystem::path& folder;
    const std::shared_ptr<const RobotModel>& robot;
    const std::atomic<bool>& cancelled;
    bool hadGridOnTables = false;
};

std::vector<double> jointsFrom(Attributes& attributes, const char* name, size_t count) {
    std::istringstream text(attributes.text(name));
    std::vector<double> joints;
    for (double joint = 0; text >> joint;) joints.push_back(joint);
    const bool areNumbers = std::all_of(joints.begin(), joints.end(), [](double joint) { return std::isfinite(joint); });
    if (joints.size() != count || !text.eof() || !areNumbers) attributes.complain(name);
    return joints;
}

ArmJob jobFrom(Attributes& attributes) {
    ArmJob job{attributes.oneOf<ArmJob::Kind>("job", kJobNames), ""};
    if (job.kind == ArmJob::Kind::Recording) job.recording = attributes.text("recording");
    return job;
}

std::optional<PartShape> shapeNamed(const std::string& name) {
    const auto found = std::find(std::begin(kShapeNames), std::end(kShapeNames), name);
    if (found == std::end(kShapeNames)) return std::nullopt;
    return static_cast<PartShape>(found - std::begin(kShapeNames));
}

MaterialLook lookNamed(Attributes& attributes) {
    const std::string name = attributes.text("look");
    const auto found = std::find_if(std::begin(kPartMaterials), std::end(kPartMaterials),
                                    [&](const PartMaterial& material) { return name == material.name; });
    if (found != std::end(kPartMaterials)) return found->look;
    attributes.complain("look");
    return {};
}

MaterialLook lookFrom(const tinyxml2::XMLElement& element, Attributes& attributes, const Part& part) {
    const MaterialLook look = element.Attribute("look") ? lookNamed(attributes) : usualLookOf(part);
    const bool hasPrintLines = element.Attribute("print_lines") && attributes.flag("print_lines");
    const bool isSmoothTable = part.shape == PartShape::Table && !hasPrintLines;
    return look == kPlastic.look && isSmoothTable ? kTableTop.look : look;
}

Vec3 sizeFrom(Attributes& attributes, const Part& part) {
    if (part.shape != PartShape::Table && !isOpenable(part) && !isControl(part) && !hasFixedSize(part)) return attributes.vector(kSizeNames, kAnySide);
    const auto side = [&](int axis) {
        const Range allowed = sideRangeOf(part, axis);
        return attributes.number(kSizeNames[axis], {allowed.low / kRoundingSlack, allowed.high * kRoundingSlack});
    };
    const double width = side(0);
    const double depth = side(1);
    if (isControl(part) && depth != width) attributes.complain(kSizeNames[1]);
    return {width, depth, side(2)};
}

PartColor colorFrom(Attributes& attributes) {
    return {attributes.number("hue", kUnit), attributes.number("strength", kUnit), attributes.number("brightness", kUnit)};
}

Opening openingFrom(Attributes& attributes, const Part& part) {
    Opening opening;
    opening.share = attributes.number("opening", kUnit);
    opening.color = {attributes.number("opening_hue", kUnit), attributes.number("opening_strength", kUnit),
                     attributes.number("opening_brightness", kUnit)};
    opening.moves = attributes.oneOf<physics::Moves>("moves", kMovesNames);
    if (part.shape == PartShape::CabinetWithDoor) opening.hingeSide = attributes.oneOf<physics::HingeSide>("hinge", kHingeSideNames);
    return opening;
}

Opening controlFrom(Attributes& attributes) {
    Opening opening;
    opening.share = attributes.number("set_to", kUnit);
    opening.color = {attributes.number("moving_hue", kUnit), attributes.number("moving_strength", kUnit), attributes.number("moving_brightness", kUnit)};
    return opening;
}

const Range kPlaceBeyondMenu{-5, 5};
const Range kUpBeyondMenu{0, 10};

bool isSamePose(const std::vector<double>& joints, const std::vector<double>& other) {
    const double kSameRadians = 1e-4;
    return std::equal(joints.begin(), joints.end(), other.begin(), other.end(), [&](double a, double b) { return std::fabs(a - b) < kSameRadians; });
}

void readRobot(const tinyxml2::XMLElement& element, Attributes& attributes, const Reading& reading, Part& part) {
    const auto anglesOfAllJoints = [&](const char* name) {
        return jointsFrom(attributes, name, reading.robot->foldedJoints.size());
    };
    part.robot = reading.robot;
    part.followsArm = attributes.flag("follows_arm");
    if (!part.followsArm || element.Attribute("joints")) part.joints = anglesOfAllJoints("joints");
    if (element.Attribute("motor_goals")) part.motorGoals = anglesOfAllJoints("motor_goals");
    const char* const maker = element.Attribute("joints_by");
    const bool isAtRest = part.motorGoals.empty() && (part.joints.empty() || isSamePose(part.joints, reading.robot->foldedJoints));
    part.jointsMadeBy = maker ? makerNamed(maker) : isAtRest ? MadeBy::Sliders : MadeBy::Unknown;
    if (part.jointsMadeBy == MadeBy::Nothing) part.jointsMadeBy = MadeBy::Unknown;
    const bool isFromBeforeLooseRobots = !element.Attribute("anchored");
    part.isAnchored = isFromBeforeLooseRobots || attributes.flag("anchored");
    const bool isFromBeforeColoredRobots = !element.Attribute("painted");
    part.isPainted = !isFromBeforeColoredRobots && attributes.flag("painted");
    if (!isFromBeforeColoredRobots) part.color = colorFrom(attributes);
    if (element.Attribute("job")) part.job = jobFrom(attributes);
    if (element.Attribute("loop")) part.job.loops = attributes.flag("loop");
    if (element.Attribute("as_real_arm")) part.job.asRealArm = attributes.flag("as_real_arm");
    if (element.Attribute("cables")) part.hasCables = attributes.flag("cables");
}

Part partFrom(const tinyxml2::XMLElement& element, size_t number, const Reading& reading, std::string& file,
              std::string& trouble) {
    Part part;
    const char* const name = element.Attribute("name");
    part.name = shownNameOf(name ? name : "", number);
    Attributes attributes(element, part.name, trouble);
    const std::optional<PartShape> shape = shapeNamed(attributes.text("shape"));
    if (!shape) attributes.complain("shape");
    part.shape = shape.value_or(PartShape::Box);
    part.xMetres = attributes.number("x", kPlaceBeyondMenu);
    part.yMetres = attributes.number("y", kPlaceBeyondMenu);
    part.upMetres = attributes.number(reading.version == 1 ? "lift" : "up", kUpBeyondMenu);
    part.turnDegrees = attributes.vector(kTurnNames, kTurnDegrees);
    giveUsualMaterial(part);
    if (part.shape == PartShape::Table) makeOf(part, kTableMaterialBeforeFilesNamedIt);
    if (part.shape == PartShape::Robot) {
        readRobot(element, attributes, reading, part);
        return part;
    }
    if (part.shape == PartShape::Stl) file = attributes.text("file");
    if (part.shape == PartShape::Stl && !isPlainMeshFileName(file)) attributes.complain("file");
    part.sizeMetres = sizeFrom(attributes, part);
    part.keepsProportions = attributes.flag("keep_proportions");
    part.isPainted = reading.version == 1 || attributes.flag("painted");
    part.color = colorFrom(attributes);
    part.hasGrid = element.Attribute("grid") ? attributes.flag("grid") : reading.hadGridOnTables && part.shape == PartShape::Table;
    if (reading.version < kFirstVersionWithMaterials) return part;
    part.isAnchored = attributes.flag("anchored");
    part.densityKgPerM3 = attributes.number("density", kDensityKgPerM3);
    part.friction = attributes.number("friction", kFriction);
    part.bounce = attributes.number("bounce", kBounce);
    part.look = lookFrom(element, attributes, part);
    if (isOpenable(part)) part.opening = openingFrom(attributes, part);
    if (isControl(part)) {
        part.opening = controlFrom(attributes);
        part.resistance = attributes.number("resistance", resistanceRangeOf(part));
    }
    return part;
}

bool sidesFit(const Part& part) {
    const double sides[3] = {part.sizeMetres.x, part.sizeMetres.y, part.sizeMetres.z};
    for (int axis = 0; axis < 3; ++axis) {
        if (isFlatAlong(part, axis) != (sides[axis] == 0)) return false;
    }
    return true;
}

void addArmOnTableOfVersion1(const tinyxml2::XMLElement& element, const Reading& reading, SceneLayout& layout, std::string& trouble) {
    layout = startingLayout(reading.robot);
    Attributes attributes(element, "the table", trouble);
    for (Part& part : layout.parts) {
        if (part.shape != PartShape::Table) continue;
        makeOf(part, kTableMaterialBeforeFilesNamedIt);
        part.hasGrid = reading.hadGridOnTables;
        part.sizeMetres = sizeFrom(attributes, part);
        part.xMetres = attributes.number("x", kPlaceBeyondMenu);
        part.yMetres = attributes.number("y", kPlaceBeyondMenu);
        for (Part& arm : layout.parts) {
            if (!arm.followsArm) continue;
            layout.floorZ += arm.upMetres - part.sizeMetres.z;
            arm.upMetres = part.sizeMetres.z;
            arm.isAnchored = true;
        }
    }
}

bool wasOverTableInVersion1(const Part& part, const Part& table) {
    const int kDirections = 64;
    const Vec3 fromTable{part.xMetres - table.xMetres, part.yMetres - table.yMetres, 0};
    for (int i = 0; i < kDirections; ++i) {
        const double angle = 2 * M_PI * i / kDirections;
        const Vec3 away{std::cos(angle), std::sin(angle), 0};
        if (dot(fromTable, away) > reachMetres(table, away) + reachMetres(part, away * -1)) return false;
    }
    return true;
}

SavedView viewFrom(const tinyxml2::XMLElement& element, std::string& trouble) {
    const Range kHoweverFar{-1e6, 1e6};
    Attributes attributes(element, "the view", trouble);
    SavedView view;
    view.camera.eye = attributes.vector(kEyeNames, kHoweverFar);
    view.camera.headingRadians = attributes.number("heading", kHoweverFar) * kRadiansPerDegree;
    view.camera.pitchRadians = attributes.number("pitch", {-90, 90}) * kRadiansPerDegree;
    if (element.Attribute("light")) view.light = attributes.text("light");
    if (element.Attribute("time_speed")) view.timeSpeed = attributes.number("time_speed", kTimeSpeed);
    return view;
}

bool readParts(const tinyxml2::XMLElement& scene, const Reading& reading, SceneLayout& layout, std::string& trouble) {
    std::map<std::string, std::shared_ptr<const ReadyMesh>> meshOfFile;
    const Part tableOfVersion1 = reading.version == 1 ? layout.parts.back() : Part{};
    size_t number = 0;
    for (const tinyxml2::XMLElement* element = scene.FirstChildElement("part"); element;
         element = element->NextSiblingElement("part")) {
        if (layout.parts.size() == kMostPartsInScene) {
            trouble = "it has more than " + std::to_string(kMostPartsInScene) + " parts.";
            return false;
        }
        std::string file;
        Part part = partFrom(*element, ++number, reading, file, trouble);
        if (!trouble.empty()) return false;
        if (part.shape == PartShape::Stl) {
            std::shared_ptr<const ReadyMesh>& mesh = meshOfFile[file];
            PartFile read;
            if (!mesh && !readPartFile(reading.folder / file, StlUnits::Metres, reading.cancelled, read, trouble)) {
                return false;
            }
            if (!mesh) mesh = read.mesh;
            part.stl = mesh;
        }
        if (!sidesFit(part)) {
            trouble = "the size of " + part.name + " is wrong.";
            return false;
        }
        if (reading.version == 1 && wasOverTableInVersion1(part, tableOfVersion1)) part.upMetres += tableOfVersion1.sizeMetres.z;
        layout.parts.push_back(part);
        if (stlTrianglesIn(layout) > kMostTrianglesInScene) {
            trouble = "its STL parts are too big together.";
            return false;
        }
    }
    return true;
}

std::string troubleWithRobots(const SceneLayout& layout) {
    const auto count = [&](auto matches) {
        return static_cast<size_t>(std::count_if(layout.parts.begin(), layout.parts.end(), matches));
    };
    if (count([](const Part& part) { return part.followsArm; }) > 1) {
        return "more than one of its robots follows the arm.";
    }
    if (count([](const Part& part) { return part.shape == PartShape::Robot; }) > kMostRobotsInScene) {
        return "it has more than " + std::to_string(kMostRobotsInScene) + " robots.";
    }
    return "";
}

bool readScene(const tinyxml2::XMLElement& scene, Reading reading, int firstId, SavedScene& saved,
               std::string& trouble) {
    if (reading.version > kVersion) {
        trouble = "it was saved by a newer version of the simulator.";
        return false;
    }
    const tinyxml2::XMLElement* const table = scene.FirstChildElement("table");
    const tinyxml2::XMLElement* const view = scene.FirstChildElement("view");
    if (reading.version < 1 || !view || (reading.version == 1 && !table)) {
        trouble = "its scene.xml is not a world of the simulator.";
        return false;
    }
    reading.hadGridOnTables = Attributes(*view, "the view", trouble).flag("table_grid");
    if (reading.version == 1) {
        addArmOnTableOfVersion1(*table, reading, saved.layout, trouble);
    } else {
        const Range kFloor{-10, 10};
        saved.layout.floorZ = Attributes(scene, "the world", trouble).number("floor", kFloor);
    }
    if (reading.version >= kFirstVersionWithMaterials) {
        saved.layout.gravityMetresPerSecond2 =
            Attributes(scene, "the world", trouble).number("gravity", kGravityMetresPerSecond2);
    }
    const Range kLampMetres{-10, 10};
    const tinyxml2::XMLElement* const lamp = scene.FirstChildElement("lamp");
    if (lamp) saved.layout.lampAt = Attributes(*lamp, "the lamp", trouble).vector(kEyeNames, kLampMetres);
    saved.view = viewFrom(*view, trouble);
    if (!trouble.empty() || !readParts(scene, reading, saved.layout, trouble)) return false;
    trouble = troubleWithRobots(saved.layout);
    for (Part& part : saved.layout.parts) part.id = firstId++;
    return trouble.empty();
}

}

size_t stlTrianglesIn(const SceneLayout& layout) {
    size_t triangles = 0;
    for (const Part& part : layout.parts) {
        if (part.stl) triangles += part.stl->mesh.triangleCount();
    }
    return triangles;
}

bool isScene(const std::filesystem::path& folder) {
    std::error_code ignored;
    return std::filesystem::is_regular_file(folder / kSceneFile, ignored);
}

std::filesystem::file_time_type savedAt(const std::filesystem::path& folder) {
    std::error_code ignored;
    return std::filesystem::last_write_time(folder / kSceneFile, ignored);
}

bool isUnfinished(const std::filesystem::path& path) {
    const std::string name = path.filename().string();
    return name.rfind(kUnfinishedStart, 0) == 0 || path.extension() == kUnfinishedEnd;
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

bool renameRecordingsInScene(const std::filesystem::path& folder, const std::function<std::string(const std::string&)>& nameAfter, std::string& error) {
    std::ifstream file(folder / kSceneFile, std::ios::binary);
    const std::string text{std::istreambuf_iterator<char>(file), {}};
    file.close();
    tinyxml2::XMLDocument document;
    const bool isXml = document.Parse(text.data(), text.size()) == tinyxml2::XML_SUCCESS;
    tinyxml2::XMLElement* const scene = isXml ? document.FirstChildElement("scene") : nullptr;
    if (!scene) {
        error = "its scene.xml is missing or damaged";
        return false;
    }
    bool isChanged = false;
    for (tinyxml2::XMLElement* part = scene->FirstChildElement("part"); part; part = part->NextSiblingElement("part")) {
        const char* const name = part->Attribute("job", kJobNames[static_cast<int>(ArmJob::Kind::Recording)]) ? part->Attribute("recording") : nullptr;
        if (!name) continue;
        const std::string before = name, after = nameAfter(before);
        if (after == before) continue;
        part->SetAttribute("recording", after.c_str());
        isChanged = true;
    }
    if (!isChanged) return true;
    tinyxml2::XMLPrinter printer;
    document.Print(&printer);
    return replaceFile(folder / kSceneFile, printer.CStr(), error);
}

bool openScene(const std::filesystem::path& folder, const std::shared_ptr<const RobotModel>& robot, int firstId,
               const std::atomic<bool>& cancelled, SavedScene& scene, std::string& error) {
    const auto fail = [&](const std::string& why) {
        error = "Could not open " + folder.filename().string() + ": " + why;
        return false;
    };
    const std::filesystem::path path = folder / kSceneFile;
    std::error_code failed;
    const size_t bytes = static_cast<size_t>(std::filesystem::file_size(path, failed));
    if (failed) return fail("its scene.xml is missing.");
    if (bytes > kMostBytesInSceneFile) return fail("its scene.xml is too big to be a world of the simulator.");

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
    const Reading reading{root->IntAttribute("version", 0), folder, robot, cancelled};
    if (!readScene(*root, reading, firstId, opened, trouble)) return fail(trouble);
    scene = std::move(opened);
    return true;
}
