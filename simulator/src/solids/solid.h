#pragma once

#include <cstdint>
#include <memory>
#include <vector>

#include "../math3d.h"
#include "../styles/studio/geometry.h"

// The surface of a thing the way the check for things inside each other sees it. It is drawn in by kDrawnInMetres all
// around, so that two things may touch: a box can stand on a table at the very height of the table's top.
class Solid {
public:
    static constexpr double kDrawnInMetres = 0.000005;

    struct Point {
        float x, y, z;
    };
    struct Box {
        Point low, high;
    };
    // The triangles from `first` on if it has any of its own, otherwise the two nodes from `first` on.
    struct Node {
        uint32_t first, triangleCount;
    };
    // Triangles that hang together. An open one, such as a sheet of paper, has no inside.
    struct Piece {
        uint32_t somePoint;
        bool isOpen;
    };

    explicit Solid(const studio::MeshData& mesh);
    Solid(const Solid& other, Vec3 stretch);

    bool isEmpty() const { return pattern_->nodes.empty(); }
    Vec3 low() const { return vec3(boxes_[0].low); }
    Vec3 high() const { return vec3(boxes_[0].high); }

    size_t triangleCount() const { return pattern_->corners.size() / 3; }
    size_t pointCount() const { return points_.size(); }
    const std::vector<Node>& nodes() const { return pattern_->nodes; }
    const std::vector<Box>& boxes() const { return boxes_; }
    const std::vector<Piece>& pieces() const { return pattern_->pieces; }
    Vec3 point(uint32_t index) const { return vec3(points_[index]); }
    Vec3 corner(uint32_t triangle, int which) const { return point(pattern_->corners[3 * triangle + which]); }
    bool isInOpenPiece(uint32_t triangle) const {
        return pattern_->hasOpenPieces && pattern_->pieces[pattern_->pieceOfTriangle[triangle]].isOpen;
    }

private:
    struct Pattern {
        std::vector<uint32_t> corners;
        std::vector<Node> nodes;
        std::vector<Piece> pieces;
        std::vector<uint32_t> pieceOfTriangle;
        bool hasOpenPieces = false;
        std::vector<Point> pointsOfMesh;
        std::vector<Point> outward;  // How far each point goes if all the faces that meet in it go outwards by 1.
    };

    static Vec3 vec3(Point p) { return {p.x, p.y, p.z}; }

    static std::shared_ptr<const Pattern> patternOf(const studio::MeshData& mesh);
    static void weld(const studio::MeshData& mesh, Pattern& pattern);
    static void findPieces(Pattern& pattern, std::vector<double>& outwardSignOfPiece);
    static void findOutward(Pattern& pattern, const std::vector<double>& outwardSignOfPiece);
    static void sortIntoTree(Pattern& pattern);
    void drawIn(Vec3 stretch);

    std::shared_ptr<const Pattern> pattern_;  // Shared by all that are the same mesh, only stretched.
    std::vector<Point> points_;
    std::vector<Box> boxes_;
};
