#pragma once

#include <memory>
#include <string>
#include <vector>

#include "materials.h"
#include "math3d.h"
#include "physics/openable_form.h"
#include "ready_mesh.h"
#include "robot_model.h"
#include "table_form.h"

struct PartColor {
    double hue = 0, strength = 0, brightness = 1;
};
Vec3 screenRgbOf(const PartColor& color);

enum class PartShape { Box, Ball, Cylinder, Cup, Bin, BoxWithLid, CabinetWithDoor, CabinetWithDrawer, Button, Switch, Knob, Stl, Table, Robot, Pad, Pencil };

struct Opening {
    double share = 0;
    physics::Moves moves = physics::Moves::Normal;
    physics::HingeSide hingeSide = physics::HingeSide::Right;
    PartColor color;
};

struct ArmJob {
    enum class Kind { HoldStill, Sliders, Recording };
    Kind kind = Kind::HoldStill;
    std::string recording;
    bool loops = false;
    bool asRealArm = false;
};

enum class MadeBy { Nothing, Hand, Sliders, Grab, Recording, Unknown };
const char* wordFor(MadeBy maker);
MadeBy makerNamed(const std::string& word);
bool isHandOrSliders(MadeBy maker);
MadeBy worseOf(MadeBy one, MadeBy other);

struct Part {
    int id = 0;
    std::string name;
    PartShape shape = PartShape::Box;
    std::shared_ptr<const ReadyMesh> stl;

    std::shared_ptr<const RobotModel> robot;
    bool followsArm = false;
    std::vector<double> joints;
    std::vector<double> motorGoals;
    MadeBy jointsMadeBy = MadeBy::Sliders;
    ArmJob job;
    bool hasCables = false;

    Vec3 sizeMetres{0.04, 0.04, 0.04};
    bool keepsProportions = false;
    double xMetres = 0;
    double yMetres = 0;
    double upMetres = 0;
    Vec3 turnDegrees;
    PartColor color;
    bool isPainted = true;
    bool hasGrid = false;

    bool isAnchored = false;
    double densityKgPerM3 = kPlastic.densityKgPerM3;
    double friction = kPlastic.friction;
    double bounce = kPlastic.bounce;

    MaterialLook look = kPlastic.look;

    Opening opening;
    double resistance = 0;
};

struct SceneLayout {
    double floorZ = 0;
    std::vector<Part> parts;
    double gravityMetresPerSecond2 = kEarth.metresPerSecond2;
    std::optional<Vec3> lampAt = std::nullopt;

    const Part* find(int id) const;
    Part* find(int id);
    const Part* arm() const;
    const Part* firstTable() const;
};

bool operator==(const Part& a, const Part& b);
bool operator==(const SceneLayout& a, const SceneLayout& b);
bool wouldBeSavedAlike(const SceneLayout& a, const SceneLayout& b);

bool hasGridOnFirstTable(const SceneLayout& layout);

constexpr Vec3 kNewTableMetres{0.60, 1.40, 0.73};

SceneLayout startingLayout(const std::shared_ptr<const RobotModel>& robot);

SceneLayout surroundingsOfArm(const SceneLayout& layout);
bool haveSameSurroundings(const SceneLayout& a, const SceneLayout& b);

double wallMetres(const Part& part);

Vec3 stretchOf(const Part& part);

double reachMetres(const Part& part, Vec3 direction);

Mat4 worldFromPart(const Part& part, double floorZ);

struct Range {
    double low = 0, high = 0;

    bool holds(double value) const { return value >= low && value <= high; }
    double nearestTo(double value) const;
};

constexpr Range kPartSideMetres{0.001, 1};
constexpr Range kTableSideMetres{0.06, 2};
constexpr Range kContainerSideMetres{0.01, 1};
constexpr Range kTableHeightMetres{0.01, 1};
constexpr Range kPartUpMetres{0, 2};
constexpr Range kPartXMetres{-1.5, 1.5};
constexpr Range kPartYMetres{-1.5, 1.5};
constexpr Range kTurnDegrees{-360, 360};
constexpr Range kDensityKgPerM3{10, 12000};
constexpr Range kFriction{0, 1};
constexpr Range kBounce{0, 1};
constexpr Range kGravityMetresPerSecond2{0, 25};
Range resistanceRangeOf(const Part& part);
bool hasFixedSize(const Part& part);
Part onStand(Part pencil, const Part& stand);
Range sideRangeOf(const Part& part, int axis);
Range allowedSideOf(const Part& part, int axis);
Vec3 sizeWithSide(const Part& part, int axis, double metres);

void giveUsualMaterial(Part& part);
bool hasMaterial(const Part& part);
bool isOfferedFor(const PartMaterial& material, const Part& part);
void makeOf(Part& part, const PartMaterial& material);
const PartMaterial* materialOf(const Part& part);
physics::Material physicsOf(const Part& part);
MaterialLook usualLookOf(const Part& part);

double volumeCubicMetres(const Part& part);
double massKg(const Part& part);

bool isFlatAlong(const Part& part, int axis);

bool isTurnedOnlyAboutZ(const Part& part);

double groundUpAt(const SceneLayout& layout, double x, double y);
