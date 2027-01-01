#include "arm_cables.h"

#include <algorithm>
#include <cmath>
#include <fstream>

namespace {

const Vec3 kPlugsWidth{0, 1, 0};

Vec3 turned(const Mat4& m, Vec3 v) { return transformPoint(m, v) - transformPoint(m, {}); }

Vec3 squareTo(Vec3 along, Vec3 across) { return normalize(across - along * dot(across, along)); }

double angleAbout(Vec3 axis, const Mat4& turn) {
    const Vec3 twiceSine{turn.at(2, 1) - turn.at(1, 2), turn.at(0, 2) - turn.at(2, 0), turn.at(1, 0) - turn.at(0, 1)};
    return std::atan2(dot(axis, twiceSine), turn.at(0, 0) + turn.at(1, 1) + turn.at(2, 2) - 1);
}

void turnWiresFromPlugToPlug(CableLine& line, double twist) {
    const auto& points = line.points;
    std::array<Vec3, kPiecesOfCable + 1> along;
    for (int i = 0; i <= kPiecesOfCable; ++i) {
        along[i] = normalize(points[std::min(i + 1, kPiecesOfCable)] - points[std::max(i - 1, 0)]);
        line.acrossWires[i] = squareTo(along[i], i == 0 ? kPlugsWidth : line.acrossWires[i - 1]);
    }
    for (int i = 0; i <= kPiecesOfCable; ++i) {
        line.acrossWires[i] = turned(rotationAboutAxis(along[i], twist * i / kPiecesOfCable), line.acrossWires[i]);
    }
}

}

std::shared_ptr<const ArmCables> ArmCables::load(const std::string& path, std::string& error) {
    auto read = std::make_shared<ArmCables>();
    std::ifstream in(path);
    std::string word;
    for (Cable& cable : read->cables_) {
        const int kMostAngles = 100;
        int angles = 0;
        in >> word;
        for (int row = 0; row < 3; ++row) {
            for (int column = 0; column < 3; ++column) in >> cable.turnAtZero.at(row, column);
        }
        in >> cable.axis.x >> cable.axis.y >> cable.axis.z >> cable.firstAngle >> cable.lastAngle >> angles;
        if (!in || word != "cable" || angles < 2 || angles > kMostAngles || cable.firstAngle >= cable.lastAngle) {
            in.setstate(std::ios::failbit);
            break;
        }
        cable.shapes.resize(angles);
        const double kMetresPerMillimetre = 0.001;
        for (Shape& shape : cable.shapes) {
            in >> shape.twist;
            for (Vec3& p : shape.points) {
                in >> p.x >> p.y >> p.z;
                p = p * kMetresPerMillimetre;
            }
        }
    }
    if (in) return read;
    error = path + " is missing or does not hold the shapes of the arm's cables.";
    return nullptr;
}

ArmCables::Shape ArmCables::shapeAt(const Cable& cable, double angle) {
    const size_t last = cable.shapes.size() - 1;
    const double at = std::clamp((angle - cable.firstAngle) / (cable.lastAngle - cable.firstAngle), 0.0, 1.0) * last;
    const size_t below = std::min(static_cast<size_t>(at), last - 1);
    const double share = at - below;
    const Shape &a = cable.shapes[below], &b = cable.shapes[below + 1];
    Shape found;
    found.twist = a.twist + (b.twist - a.twist) * share;
    for (size_t i = 0; i < found.points.size(); ++i) found.points[i] = a.points[i] + (b.points[i] - a.points[i]) * share;
    return found;
}

std::array<CableLine, kCablesOfArm> ArmCables::linesInRoom(const ServoPlaces& roomFromServos) const {
    std::array<CableLine, kCablesOfArm> lines;
    for (int i = 0; i < kCablesOfArm; ++i) {
        Mat4 turn = inverse(roomFromServos[i]) * roomFromServos[i + 1];
        for (int row = 0; row < 3; ++row) turn.at(row, 3) = 0;
        const Shape shape = shapeAt(cables_[i], angleAbout(cables_[i].axis, turn * inverse(cables_[i].turnAtZero)));
        lines[i].points = shape.points;
        turnWiresFromPlugToPlug(lines[i], shape.twist);
        for (Vec3& point : lines[i].points) point = transformPoint(roomFromServos[i], point);
        for (Vec3& across : lines[i].acrossWires) across = turned(roomFromServos[i], across);
    }
    return lines;
}

std::vector<Mat4> ArmCables::roomFromPieces(const ServoPlaces& roomFromServos) const {
    std::vector<Mat4> pieces;
    for (const CableLine& line : linesInRoom(roomFromServos)) {
        for (int i = 0; i < kPiecesOfCable; ++i) {
            const Vec3 z = line.points[i + 1] - line.points[i], along = normalize(z);
            const Vec3 x = squareTo(along, line.acrossWires[i] + line.acrossWires[i + 1]), y = cross(along, x);
            Mat4 piece = translation(line.points[i]);
            for (int row = 0; row < 3; ++row) {
                piece.at(row, 0) = alongAxis(x, row);
                piece.at(row, 1) = alongAxis(y, row);
                piece.at(row, 2) = alongAxis(z, row);
            }
            pieces.push_back(piece);
        }
    }
    return pieces;
}

Mesh makeCablePiece() {
    const double kReachesIntoNextPiece = 0.05;
    const int kSides = 12;
    Mesh mesh;
    const auto add = [&](double wireX, int side, double z) {
        const double angle = 2 * M_PI * (side % kSides) / kSides, x = std::cos(angle), y = std::sin(angle);
        for (const double value : {wireX + kWireRadiusMetres * x, kWireRadiusMetres * y, z, x, y, 0.0}) {
            mesh.vertices.push_back(static_cast<float>(value));
        }
    };
    const double low = -kReachesIntoNextPiece, high = 1 + kReachesIntoNextPiece;
    for (const int wire : {-1, 0, 1}) {
        const double wireX = wire * kBetweenWiresMetres;
        for (int side = 0; side < kSides; ++side) {
            add(wireX, side, low), add(wireX, side + 1, low), add(wireX, side + 1, high);
            add(wireX, side, low), add(wireX, side + 1, high), add(wireX, side, high);
        }
    }
    const double halfWidth = kBetweenWiresMetres + kWireRadiusMetres;
    mesh.low = {-halfWidth, -kWireRadiusMetres, low};
    mesh.high = {halfWidth, kWireRadiusMetres, high};
    return mesh;
}

Material materialOfCable() {
    return {{0.5, 0.5, 0.5}, 0.42, 0, Pattern::Cable};
}
