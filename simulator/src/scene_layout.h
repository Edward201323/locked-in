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

// Lengths are in metres, in the room's frame: z goes up, and where the arm stands at first is x = y = 0.

// Each from 0 to 1, as one sees them on a screen.
struct PartColor {
    double hue = 0, strength = 0, brightness = 1;
};
Vec3 screenRgbOf(const PartColor& color);

enum class PartShape { Box, Ball, Cylinder, Cup, Bin, BoxWithLid, CabinetWithDoor, CabinetWithDrawer, Button, Switch, Knob, Stl, Table, Robot };

// What a part that opens has besides. See openable_part.h.
struct Opening {
    double share = 0;  // 0 is shut, 1 is as far as it goes. This is how it is placed, and what physics begins with.
    physics::Moves moves = physics::Moves::Normal;
    physics::HingeSide hingeSide = physics::HingeSide::Right;  // Only a door can have it on the left.
    PartColor color;  // Of the lid, the door or the drawer. The frame has the part's own.
};

struct ArmJob {
    enum class Kind { HoldStill, Sliders, Recording };
    Kind kind = Kind::HoldStill;
    std::string recording;
    bool loops = false;
};

// Everything in a scene is a part, the table and the arm too.
struct Part {
    int id = 0;  // Tells parts apart while the program runs. Not saved.
    std::string name;
    PartShape shape = PartShape::Box;
    std::shared_ptr<const ReadyMesh> stl;  // Only for PartShape::Stl. Its middle is at the origin.

    // Only for PartShape::Robot, which has no size of its own.
    std::shared_ptr<const RobotModel> robot;
    bool followsArm = false;     // At most one robot in the scene does: it moves as the real arm, a recording or the sliders do.
    std::vector<double> joints;  // How it stands. The one that follows the arm can have none: then it is at rest.
    std::vector<double> motorGoals;
    ArmJob job;

    // Along the part's own axes, before it is turned. Of a part that opens: while it is shut, and without its handle.
    Vec3 sizeMetres{0.04, 0.04, 0.04};
    bool keepsProportions = false;
    double xMetres = 0;
    double yMetres = 0;
    double upMetres = 0;  // From the floor to its lowest point. For a robot, to the lowest point of its base.
    Vec3 turnDegrees;     // About the room's x axis first, then y, then z.
    PartColor color;
    bool isPainted = true;  // A table that is not shows what it is made of.
    bool hasGrid = false;

    // For physics. A robot is not made of one material. The base of one that is anchored is held, and its motors hold its pose.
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
    const Part* arm() const;  // The robot that follows the arm, or null in a scene without one.
    const Part* firstTable() const;
};

bool operator==(const Part& a, const Part& b);
bool operator==(const SceneLayout& a, const SceneLayout& b);
// Whether their files would hold the same. The ids are not in it, and opening a scene gives its parts new ones.
bool wouldBeSavedAlike(const SceneLayout& a, const SceneLayout& b);

bool hasGridOnFirstTable(const SceneLayout& layout);

// Of a new one, in a new world and from the Toolbox. The arm looks across the short side.
constexpr Vec3 kNewTableMetres{0.60, 1.40, 0.73};

// The arm on its table, as the program starts.
SceneLayout startingLayout(const std::shared_ptr<const RobotModel>& robot);

// What the arm must not hit, and where it stands: the same layout with only the arm, the tables and the floor.
SceneLayout surroundingsOfArm(const SceneLayout& layout);
bool haveSameSurroundings(const SceneLayout& a, const SceneLayout& b);

// Of a cup, a bin or a part that opens, whose floor is as thick. It stays the same when one is made larger.
double wallMetres(const Part& part);

// From the mesh of an STL part to the part's size.
Vec3 stretchOf(const Part& part);

// How far the part goes from its middle in a direction of the room. A robot's middle is where its base turns, and only
// its base counts. What opens counts as it stands, with its handle.
double reachMetres(const Part& part, Vec3 direction);

// The part's axes and middle in the room.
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
Range sideRangeOf(const Part& part, int axis);
// How long a side may get, with the others that go along if the part keeps its proportions. Of a side far thinner than
// the others no length may fit, and then the range is empty.
Range allowedSideOf(const Part& part, int axis);
Vec3 sizeWithSide(const Part& part, int axis, double metres);

// What a new part of its shape is made of, and whether it is anchored.
void giveUsualMaterial(Part& part);
bool hasMaterial(const Part& part);
bool isOfferedFor(const PartMaterial& material, const Part& part);
void makeOf(Part& part, const PartMaterial& material);
// The material that has the part's numbers and its look, if one does.
const PartMaterial* materialOf(const Part& part);
// The part's own numbers. What no part has one for, how hard it is to roll, goes with its look.
physics::Material physicsOf(const Part& part);
// The look that goes with the part's numbers. With numbers of its own it is that of plastic.
MaterialLook usualLookOf(const Part& part);

double volumeCubicMetres(const Part& part);
double massKg(const Part& part);

// A mesh from a file can be flat. Then the side it does not have is 0 and stays 0.
bool isFlatAlong(const Part& part, int axis);

bool isTurnedOnlyAboutZ(const Part& part);

// Where a thing put down at a place would stand: on the highest level table there, or else on the floor.
double groundUpAt(const SceneLayout& layout, double x, double y);
