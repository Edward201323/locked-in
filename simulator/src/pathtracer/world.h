#pragma once

#include <map>
#include <memory>
#include <vector>

#include "../math3d.h"
#include "scene_types.h"
#include "tree.h"

namespace drawing {
struct PadPicture;
}

namespace pathtracer {

class Shape {
public:
    Shape(const std::vector<float>& vertices, int floatsPerVertex, const std::vector<uint32_t>& indices);

    struct Hit {
        float distance = kNoHitDistanceMetres;
        uint32_t triangle = 0;
        float u = 0, v = 0;
    };

    bool nearest(Ray ray, Hit& hit) const;
    bool blocked(Ray ray, float distance) const;
    bool nearestByBruteForce(Ray ray, Hit& hit) const;
    bool blockedByBruteForce(Ray ray, float distance) const;

    const std::vector<Corner>& corners() const { return corners_; }
    const std::vector<uint32_t>& indices() const { return indices_; }
    size_t triangleCount() const { return indices_.size() / 3; }
    const Box& box() const { return box_; }
    bool closed() const { return closed_; }

private:
    struct Triangle {
        float3 a, b, c;
    };

    std::vector<Corner> corners_;
    std::vector<uint32_t> indices_;
    std::vector<Triangle> trianglesInTreeOrder_;
    BoundingVolumeHierarchy tree_;
    Box box_;
    bool closed_ = false;
};

class World {
public:
    World();

    int add(std::shared_ptr<const Shape> shape);
    void place(int shape, const Mat4& toWorld, const Look& look, int partId = 0, std::shared_ptr<const drawing::PadPicture> drawn = nullptr);
    void finish();

    struct Hit : Shape::Hit {
        int thing = -1;
    };
    bool nearest(Ray ray, Hit& hit) const;
    bool nearestByBruteForce(Ray ray, Hit& hit) const;
    bool blocked(Ray ray, float distance) const;
    bool blockedByBruteForce(Ray ray, float distance) const;

    bool nearestPoint(Ray ray, Found& found, const Placement*& placement) const;
    bool nearestOnThing(Ray localRay, float maxDistance, int thing, Found& found) const;

    Room room;

    const std::vector<std::shared_ptr<const Shape>>& shapes() const { return shapes_; }
    size_t thingCount() const { return shapeOfThing_.size(); }
    const Placement& placement(size_t thing) const { return placements_[thing]; }
    int shapeOf(size_t thing) const { return shapeOfThing_[thing]; }
    struct Drawn {
        std::shared_ptr<const drawing::PadPicture> picture;
        std::vector<const uchar*> tiles;
    };
    const Drawn* drawnOn(size_t thing) const {
        const auto found = drawnOnThing_.find(thing);
        return found == drawnOnThing_.end() ? nullptr : found->second.get();
    }
    int partOf(size_t thing) const { return partOfThing_[thing]; }
    size_t triangleCount() const;

private:
    const Shape& shapeAt(size_t thing) const { return *shapes_[shapeOfThing_[thing]]; }
    Ray toLocalFrame(size_t thing, Ray ray) const;
    void describeHit(int thing, const Shape::Hit& hit, Found& found) const;

    std::vector<std::shared_ptr<const Shape>> shapes_;
    std::vector<int> shapeOfThing_, partOfThing_;
    std::vector<Placement> placements_;
    std::map<size_t, std::shared_ptr<const Drawn>> drawnOnThing_;
    BoundingVolumeHierarchy tree_;
};

const std::vector<float2>& coatReflectanceTable();

Softbox makeSoftbox(Vec3 centre, Vec3 halfAcross, Vec3 halfUp, Vec3 radiance, double spotShareOfPower,
                    double spotSigmaOverHalfSize, bool isRound = false);

inline float3 toFloat(Vec3 v) {
    return vec3(static_cast<float>(v.x), static_cast<float>(v.y), static_cast<float>(v.z));
}

}
