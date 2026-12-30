#pragma once

#include <cstdint>
#include <memory>
#include <vector>

#include "../math3d.h"
#include "../styles/studio/geometry.h"

class Solid {
public:
    static constexpr double kDrawnInMetres = 0.000005;

    struct Point {
        float x, y, z;
    };
    struct Box {
        Point low, high;
    };
    struct Node {
        uint32_t firstTriangleOrNode, triangleCount;

        bool isLeaf() const { return triangleCount > 0; }
        uint32_t firstTriangle() const { return firstTriangleOrNode; }
        uint32_t endTriangle() const { return firstTriangleOrNode + triangleCount; }
        uint32_t child(uint32_t firstOrSecond) const { return firstTriangleOrNode + firstOrSecond; }
    };
    struct Piece {
        uint32_t somePoint;
        bool isOpen;
    };

    explicit Solid(const studio::MeshData& mesh);
    Solid(const Solid& other, Vec3 stretch);

    bool isEmpty() const { return unstretched_->nodes.empty(); }
    Vec3 low() const { return vec3(boxes_[0].low); }
    Vec3 high() const { return vec3(boxes_[0].high); }

    size_t triangleCount() const { return unstretched_->corners.size() / 3; }
    size_t pointCount() const { return points_.size(); }
    const std::vector<Node>& nodes() const { return unstretched_->nodes; }
    const std::vector<Box>& boxes() const { return boxes_; }
    const std::vector<Piece>& pieces() const { return unstretched_->pieces; }
    Vec3 point(uint32_t index) const { return vec3(points_[index]); }
    Vec3 corner(uint32_t triangle, int which) const { return point(unstretched_->corners[3 * triangle + which]); }
    bool isInOpenPiece(uint32_t triangle) const {
        return unstretched_->hasOpenPieces && unstretched_->pieces[unstretched_->pieceOfTriangle[triangle]].isOpen;
    }

private:
    struct UnstretchedMesh {
        std::vector<uint32_t> corners;
        std::vector<Node> nodes;
        std::vector<Piece> pieces;
        std::vector<uint32_t> pieceOfTriangle;
        bool hasOpenPieces = false;
        std::vector<Point> pointsOfMesh;
        std::vector<Point> outwardPerUnit;
    };

    static Vec3 vec3(Point p) { return {p.x, p.y, p.z}; }

    static std::shared_ptr<const UnstretchedMesh> unstretchedMeshOf(const studio::MeshData& mesh);
    static void weld(const studio::MeshData& mesh, UnstretchedMesh& unstretched);
    static void findPieces(UnstretchedMesh& unstretched, std::vector<double>& outwardSignOfPiece);
    static void findOutward(UnstretchedMesh& unstretched, const std::vector<double>& outwardSignOfPiece);
    static void sortIntoTree(UnstretchedMesh& unstretched);
    void drawIn(Vec3 stretch);

    std::shared_ptr<const UnstretchedMesh> unstretched_;
    std::vector<Point> points_;
    std::vector<Box> boxes_;
};
