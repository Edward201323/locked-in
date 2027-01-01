#pragma once

#include <array>
#include <memory>
#include <string>
#include <vector>

#include "math3d.h"
#include "scene.h"
#include "stl.h"

constexpr int kServosOfArm = 6;
constexpr int kCablesOfArm = kServosOfArm - 1;
constexpr int kPiecesOfCable = 16;
constexpr double kWireRadiusMetres = 0.00065;
constexpr double kBetweenWiresMetres = 0.0013;

using ServoPlaces = std::array<Mat4, kServosOfArm>;

struct CableLine {
    std::array<Vec3, kPiecesOfCable + 1> points;
    std::array<Vec3, kPiecesOfCable + 1> acrossWires;
};

class ArmCables {
public:
    static std::shared_ptr<const ArmCables> load(const std::string& path, std::string& error);

    std::array<CableLine, kCablesOfArm> linesInRoom(const ServoPlaces& roomFromServos) const;
    std::vector<Mat4> roomFromPieces(const ServoPlaces& roomFromServos) const;

private:
    struct Shape {
        std::array<Vec3, kPiecesOfCable + 1> points;
        double twist = 0;
    };
    struct Cable {
        Mat4 turnAtZero;
        Vec3 axis;
        double firstAngle = 0, lastAngle = 0;
        std::vector<Shape> shapes;
    };

    static Shape shapeAt(const Cable& cable, double angle);

    std::array<Cable, kCablesOfArm> cables_;
};

Mesh makeCablePiece();
Material materialOfCable();
