#pragma once

#include <memory>
#include <vector>

#include "../math3d.h"
#include "kernel.h"
#include "tree.h"

namespace pathtracer {

// A thing's triangles in its own frame, ready to be hit by rays. Made once; any number of things can share it.
class Shape {
public:
    // `vertices` holds `floatsPerVertex` numbers for each corner, the first six of them position and normal. Triangles
    // without an area are left out.
    Shape(const std::vector<float>& vertices, int floatsPerVertex, const std::vector<uint32_t>& indices);

    struct Hit {
        float away = kFar;
        uint32_t triangle = 0;
        float u = 0, v = 0;  // how much of the second and the third corner
    };

    // The nearest triangle the ray reaches before hit.away. The direction can have any length, which `away` is counted in.
    bool nearest(Ray ray, Hit& hit) const;
    bool blocked(Ray ray, float distance) const;
    // The same by asking every triangle, for checking the two above.
    bool nearestOfAll(Ray ray, Hit& hit) const;
    bool blockedByAny(Ray ray, float distance) const;

    const std::vector<Corner>& corners() const { return corners_; }
    const std::vector<uint32_t>& indices() const { return indices_; }  // three for each triangle
    size_t triangleCount() const { return indices_.size() / 3; }
    const Box& box() const { return box_; }
    // Whether the surface has no holes, so that it has an inside for light to travel in.
    bool closed() const { return closed_; }
    const Tree& tree() const { return tree_; }

private:
    struct Triangle {
        float3 a, b, c;
    };

    std::vector<Corner> corners_;
    std::vector<uint32_t> indices_;
    std::vector<Triangle> triangles_;  // the same once more, in the tree's order
    Tree tree_;
    Box box_;
    bool closed_ = false;
};

// Everything there is to see: shapes in their places, the lamps, the room and the paper. Nothing here needs a window.
//
//     World world;
//     const int ball = world.add(std::make_shared<Shape>(...));
//     world.place(ball, translation({0, 0, 0.1}), {vec3(0.8f), vec3(0), 0.5f, 0, kPlain});
//     world.room.domeLevel = 1;
//     world.finish();
class World {
public:
    World();

    int add(std::shared_ptr<const Shape> shape);
    void place(int shape, const Mat4& toWorld, const Look& look);
    // Has to be called when everything is in its place, before any ray is sent.
    void finish();

    struct Hit : Shape::Hit {
        int thing = -1;
    };
    // The nearest thing a ray reaches before `hit.away`, through the trees, and by asking every triangle there is.
    bool nearest(Ray ray, Hit& hit) const;
    bool nearestOfAll(Ray ray, Hit& hit) const;
    bool blocked(Ray ray, float distance) const;
    bool blockedByAny(Ray ray, float distance) const;

    // What tracePath() asks for.
    bool nearest(Ray ray, Found& found, const Placement*& placement) const;
    bool leaves(Ray ray, float distance, int thing, Found& found) const;

    // The lamps, the room's own light, and the paper. Empty and dark at first.
    Room room;

    const std::vector<std::shared_ptr<const Shape>>& shapes() const { return shapes_; }
    size_t thingCount() const { return things_.size(); }
    const Placement& placement(size_t thing) const { return placements_[thing]; }
    int shapeOf(size_t thing) const { return things_[thing]; }
    size_t triangleCount() const;

private:
    Ray inFrameOf(size_t thing, Ray ray) const;
    void fill(int thing, const Shape::Hit& hit, Found& found) const;

    std::vector<std::shared_ptr<const Shape>> shapes_;
    std::vector<int> things_;  // the shape of each
    std::vector<Placement> placements_;
    Tree tree_;
};

// The table for kernel.h's glossAt(): worked out once, when it is first asked for.
const std::vector<float2>& glossTable();

// A lamp around `centre` that shines towards cross(up, across). For the rest see Softbox.
Softbox makeSoftbox(Vec3 centre, Vec3 across, Vec3 up, Vec3 radiance, double lamp, double spread);

inline float3 toFloat(Vec3 v) { return vec3(static_cast<float>(v.x), static_cast<float>(v.y), static_cast<float>(v.z)); }

}
