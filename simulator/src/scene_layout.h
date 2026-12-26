#pragma once

#include <memory>
#include <string>
#include <vector>

#include "math3d.h"
#include "ready_mesh.h"

// Lengths are in metres, in the room's frame: the arm's base is at x = y = 0, and z goes up.

struct Table {
    double widthMetres = 0.52;
    double depthMetres = 0.40;
    double heightMetres = 0.03;
    double centreXMetres = 0.09;
    double centreYMetres = 0;

    // Seen from above, from its outline with the rounded corners. Negative over the table.
    double distanceTo(double x, double y) const;
};

struct Ground {
    Table table;
    double tableTopZ = 0;

    double floorZ() const { return tableTopZ - table.heightMetres; }
    double heightAt(double x, double y) const { return highestWithin(x, y, 0); }
    double highestWithin(double x, double y, double radius) const;
};

// Each from 0 to 1, as one sees them on a screen.
struct PartColor {
    double hue = 0, strength = 0, brightness = 1;
};
Vec3 screenRgbOf(const PartColor& color);
// The shares of red, green and blue light that a part of this colour throws back.
Vec3 reflectanceOf(const PartColor& color);

enum class PartShape { Box, Ball, Cylinder, Stl };

struct Part {
    int id = 0;  // Tells parts apart while the program runs. Not saved.
    std::string name;
    PartShape shape = PartShape::Box;
    std::shared_ptr<const ReadyMesh> stl;  // Only for PartShape::Stl. Its middle is at the origin.

    Vec3 sizeMetres{0.04, 0.04, 0.04};  // Along the part's own axes, before it is turned.
    bool keepsProportions = false;
    double xMetres = 0;
    double yMetres = 0;
    double liftMetres = 0;  // From the table or the floor under it to its lowest point.
    Vec3 turnDegrees;       // About the room's x axis first, then y, then z.
    PartColor color;
};

struct SceneLayout {
    Table table;
    std::vector<Part> parts;
};

bool operator==(const Table& a, const Table& b);
bool operator==(const Part& a, const Part& b);
bool operator==(const SceneLayout& a, const SceneLayout& b);

// From the mesh of an STL part to the part's size.
Vec3 stretchOf(const Part& part);

// How far the part goes from its middle in a direction of the room.
double reachMetres(const Part& part, Vec3 direction);

bool standsOnTable(const Part& part, const Table& table);

// The part's axes and middle in the room. Its lowest point is at liftMetres above what it stands on.
Mat4 worldFromPart(const Part& part, const Ground& ground);

struct Range {
    double low = 0, high = 0;

    bool holds(double value) const { return value >= low && value <= high; }
    double nearestTo(double value) const;
};

struct Footprint {
    double lowX = 0, highX = 0, lowY = 0, highY = 0;
};

// Within these the table is always under the whole base of the arm.
struct TableRanges {
    Range width, depth, height, centreX, centreY;

    bool hold(const Table& table) const;
};
TableRanges tableRangesFor(const Table& table, const Footprint& armBase);

constexpr Range kPartSideMetres{0.001, 1};
constexpr Range kPartLiftMetres{0, 1};
struct PlaceRanges {
    Range x, y;
};
PlaceRanges partPlacesAround(const Table& table);

// A mesh from a file can be flat. Then the side it does not have is 0 and stays 0.
bool isFlatAlong(const Part& part, int axis);
