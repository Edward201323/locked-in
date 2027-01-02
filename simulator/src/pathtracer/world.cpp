#include "world.h"

#include <algorithm>
#include <cmath>
#include <map>
#include <tuple>
#include <unordered_map>

#include "../drawing/pad_picture.h"
#include "drawn_paper.h"
#include "reflection.h"

namespace pathtracer {

namespace {

constexpr bool isSameLevel(int level) {
    const drawing::PicturePlace place = drawing::placeOfLevel(level);
    return place.firstTile == kFirstTileOfLevel[level] && place.width == kPaperColumns >> level && place.height == kPaperRows >> level;
}
static_assert(kLevelsOfPaper == drawing::kLevelsOfPicture && kSideOfTile == drawing::kTileSide);
static_assert(isSameLevel(0) && isSameLevel(1) && isSameLevel(2) && isSameLevel(3) && isSameLevel(4) && isSameLevel(5) && isSameLevel(6));

int largestAxis(float3 size) {
    if (size.x > size.y) return size.x > size.z ? 0 : 2;
    return size.y > size.z ? 1 : 2;
}

struct ShearedRay {
    float3 origin;
    int xAxis, yAxis, zAxis;
    float shearX, shearY, scaleZ;

    explicit ShearedRay(Ray ray) : origin(ray.origin) {
        const float3 direction = ray.direction;
        zAxis = largestAxis(abs(direction));
        xAxis = (zAxis + 1) % 3;
        yAxis = (xAxis + 1) % 3;
        if (direction[zAxis] < 0) std::swap(xAxis, yAxis);
        shearX = direction[xAxis] / direction[zAxis];
        shearY = direction[yAxis] / direction[zAxis];
        scaleZ = 1 / direction[zAxis];
    }
};

bool intersectWatertight(const ShearedRay& ray, float3 cornerA, float3 cornerB, float3 cornerC, Shape::Hit& hit) {
#pragma clang fp contract(off)
    const float3 a = cornerA - ray.origin;
    const float3 b = cornerB - ray.origin;
    const float3 c = cornerC - ray.origin;
    const float ax = a[ray.xAxis] - ray.shearX * a[ray.zAxis];
    const float ay = a[ray.yAxis] - ray.shearY * a[ray.zAxis];
    const float bx = b[ray.xAxis] - ray.shearX * b[ray.zAxis];
    const float by = b[ray.yAxis] - ray.shearY * b[ray.zAxis];
    const float cx = c[ray.xAxis] - ray.shearX * c[ray.zAxis];
    const float cy = c[ray.yAxis] - ray.shearY * c[ray.zAxis];
    float weightA = cx * by - cy * bx;
    float weightB = ax * cy - ay * cx;
    float weightC = bx * ay - by * ax;
    const bool onAnEdgeInFloatPrecision = weightA == 0 || weightB == 0 || weightC == 0;
    if (onAnEdgeInFloatPrecision) {
        weightA = static_cast<float>(static_cast<double>(cx) * by - static_cast<double>(cy) * bx);
        weightB = static_cast<float>(static_cast<double>(ax) * cy - static_cast<double>(ay) * cx);
        weightC = static_cast<float>(static_cast<double>(bx) * ay - static_cast<double>(by) * ax);
    }
    const bool anyNegative = weightA < 0 || weightB < 0 || weightC < 0;
    const bool anyPositive = weightA > 0 || weightB > 0 || weightC > 0;
    if (anyNegative && anyPositive) return false;
    const float weightSum = weightA + weightB + weightC;
    if (weightSum == 0) return false;
    const float distance = (weightA * ray.scaleZ * a[ray.zAxis] + weightB * ray.scaleZ * b[ray.zAxis] +
                            weightC * ray.scaleZ * c[ray.zAxis]) / weightSum;
    if (!(distance > 0 && distance < hit.distance)) return false;
    hit.distance = distance;
    hit.u = weightB / weightSum;
    hit.v = weightC / weightSum;
    return true;
}

bool isClosed(const std::vector<Corner>& corners, const std::vector<uint32_t>& indices) {
    if (indices.empty()) return false;
    std::map<std::tuple<float, float, float>, uint32_t> pointAt;
    std::vector<uint32_t> pointOfCorner;
    for (const Corner& corner : corners) {
        const float3 p = corner.position;
        const uint32_t newPoint = static_cast<uint32_t>(pointAt.size());
        pointOfCorner.push_back(pointAt.try_emplace({p.x, p.y, p.z}, newPoint).first->second);
    }
    std::unordered_map<uint64_t, int> forwardMinusBackwardUses;
    forwardMinusBackwardUses.reserve(indices.size());
    for (size_t i = 0; i < indices.size(); ++i) {
        const size_t nextInTriangle = i % 3 == 2 ? i - 2 : i + 1;
        const uint64_t from = pointOfCorner[indices[i]];
        const uint64_t to = pointOfCorner[indices[nextInTriangle]];
        if (from < to) ++forwardMinusBackwardUses[from << 32 | to];
        if (from > to) --forwardMinusBackwardUses[to << 32 | from];
    }
    return std::all_of(forwardMinusBackwardUses.begin(), forwardMinusBackwardUses.end(),
                       [](const auto& edgeAndUses) { return edgeAndUses.second == 0; });
}

Mat4 inverseOf(const Mat4& m) {
    const Vec3 a{m.at(0, 0), m.at(1, 0), m.at(2, 0)};
    const Vec3 b{m.at(0, 1), m.at(1, 1), m.at(2, 1)};
    const Vec3 c{m.at(0, 2), m.at(1, 2), m.at(2, 2)};
    const Vec3 shift{m.at(0, 3), m.at(1, 3), m.at(2, 3)};
    const double determinant = dot(a, cross(b, c));
    const Vec3 rows[3] = {cross(b, c) * (1 / determinant), cross(c, a) * (1 / determinant),
                          cross(a, b) * (1 / determinant)};
    Mat4 inverse;
    for (int row = 0; row < 3; ++row) {
        inverse.at(row, 0) = rows[row].x;
        inverse.at(row, 1) = rows[row].y;
        inverse.at(row, 2) = rows[row].z;
        inverse.at(row, 3) = -dot(rows[row], shift);
    }
    return inverse;
}

Box transformedBounds(const Box& box, const float4* toWorld) {
    Box bounds;
    for (int corner = 0; corner < 8; ++corner) {
        const float x = corner & 1 ? box.high.x : box.low.x;
        const float y = corner & 2 ? box.high.y : box.low.y;
        const float z = corner & 4 ? box.high.z : box.low.z;
        bounds.add(transformPoint(toWorld, vec3(x, y, z)));
    }
    const float roundingSlack = 1e-6f * (1 + brightest(max(abs(bounds.low), abs(bounds.high))));
    bounds.low -= roundingSlack;
    bounds.high += roundingSlack;
    return bounds;
}

}

Shape::Shape(const std::vector<float>& vertices, int floatsPerVertex, const std::vector<uint32_t>& indices) {
    const uint32_t kMaxTrianglesInLeaf = 4;
    corners_.resize(vertices.size() / floatsPerVertex);
    for (size_t i = 0; i < corners_.size(); ++i) {
        const float* v = &vertices[i * floatsPerVertex];
        corners_[i] = {vec3(v[0], v[1], v[2]), vec3(v[3], v[4], v[5])};
    }
    std::vector<Box> boxes;
    for (size_t i = 0; i + 2 < indices.size(); i += 3) {
        const float3 a = corners_[indices[i]].position;
        const float3 b = corners_[indices[i + 1]].position;
        const float3 c = corners_[indices[i + 2]].position;
        const bool hasNoArea = length(cross(b - a, c - a)) == 0;
        if (hasNoArea) continue;
        indices_.insert(indices_.end(), {indices[i], indices[i + 1], indices[i + 2]});
        Box box;
        box.add(a);
        box.add(b);
        box.add(c);
        boxes.push_back(box);
        box_.add(box);
    }
    closed_ = isClosed(corners_, indices);
    tree_ = buildHierarchy(boxes, kMaxTrianglesInLeaf);
    trianglesInTreeOrder_.reserve(boxes.size());
    for (uint32_t triangle : tree_.itemOrder) {
        const uint32_t* corner = &indices_[triangle * 3];
        trianglesInTreeOrder_.push_back(
            {corners_[corner[0]].position, corners_[corner[1]].position, corners_[corner[2]].position});
    }
}

bool Shape::nearest(Ray ray, Hit& hit) const {
    const ShearedRay shearedRay(ray);
    bool found = false;
    visitLeavesNearestFirst(tree_, ray, hit.distance, [&](uint32_t first, uint32_t count) {
        for (uint32_t i = first; i < first + count; ++i) {
            const Triangle& triangle = trianglesInTreeOrder_[i];
            if (!intersectWatertight(shearedRay, triangle.a, triangle.b, triangle.c, hit)) continue;
            hit.triangle = tree_.itemOrder[i];
            found = true;
        }
        return AfterLeaf::Continue;
    });
    return found;
}

bool Shape::blocked(Ray ray, float distance) const {
    const ShearedRay shearedRay(ray);
    Hit hit;
    hit.distance = distance;
    return visitLeavesNearestFirst(tree_, ray, distance, [&](uint32_t first, uint32_t count) {
        for (uint32_t i = first; i < first + count; ++i) {
            const Triangle& triangle = trianglesInTreeOrder_[i];
            if (intersectWatertight(shearedRay, triangle.a, triangle.b, triangle.c, hit)) return AfterLeaf::Stop;
        }
        return AfterLeaf::Continue;
    });
}

bool Shape::nearestByBruteForce(Ray ray, Hit& hit) const {
    const ShearedRay shearedRay(ray);
    bool found = false;
    for (size_t i = 0; i < trianglesInTreeOrder_.size(); ++i) {
        const Triangle& triangle = trianglesInTreeOrder_[i];
        if (!intersectWatertight(shearedRay, triangle.a, triangle.b, triangle.c, hit)) continue;
        hit.triangle = tree_.itemOrder[i];
        found = true;
    }
    return found;
}

bool Shape::blockedByBruteForce(Ray ray, float distance) const {
    Hit hit;
    hit.distance = distance;
    return nearestByBruteForce(ray, hit);
}

World::World() : room{} {}

int World::add(std::shared_ptr<const Shape> shape) {
    shapes_.push_back(std::move(shape));
    return static_cast<int>(shapes_.size()) - 1;
}

void World::place(int shape, const Mat4& toWorld, const Look& look, int partId, std::shared_ptr<const drawing::PadPicture> drawn) {
    Placement placement;
    const Mat4 toLocal = inverseOf(toWorld);
    for (int row = 0; row < 3; ++row) {
        for (int column = 0; column < 4; ++column) {
            placement.toWorld[row][column] = static_cast<float>(toWorld.at(row, column));
            placement.toLocal[row][column] = static_cast<float>(toLocal.at(row, column));
        }
    }
    placement.look = look;
    std::shared_ptr<Drawn> onThing;
    if (drawn) {
        onThing = std::make_shared<Drawn>();
        for (const std::shared_ptr<const drawing::Tile>& tile : drawn->tiles) onThing->tiles.push_back(tile->data());
        onThing->picture = std::move(drawn);
        placement.look.tilesOfPaper = onThing->tiles.data();
    }
    drawnOnThing_.push_back(onThing);
    shapeOfThing_.push_back(shape);
    partOfThing_.push_back(partId);
    placements_.push_back(placement);
}

void World::finish() {
    const uint32_t kMaxThingsInLeaf = 1;
    std::vector<Box> boxes;
    for (size_t thing = 0; thing < thingCount(); ++thing) {
        boxes.push_back(transformedBounds(shapeAt(thing).box(), placements_[thing].toWorld));
    }
    tree_ = buildHierarchy(boxes, kMaxThingsInLeaf);
}

size_t World::triangleCount() const {
    size_t count = 0;
    for (size_t thing = 0; thing < thingCount(); ++thing) count += shapeAt(thing).triangleCount();
    return count;
}

Ray World::toLocalFrame(size_t thing, Ray ray) const {
    const Placement& placement = placements_[thing];
    return {transformPoint(placement.toLocal, ray.origin), transformDirection(placement.toLocal, ray.direction)};
}

bool World::nearest(Ray ray, Hit& hit) const {
    bool found = false;
    visitLeavesNearestFirst(tree_, ray, hit.distance, [&](uint32_t first, uint32_t count) {
        for (uint32_t i = first; i < first + count; ++i) {
            const uint32_t thing = tree_.itemOrder[i];
            if (!shapeAt(thing).nearest(toLocalFrame(thing, ray), hit)) continue;
            hit.thing = static_cast<int>(thing);
            found = true;
        }
        return AfterLeaf::Continue;
    });
    return found;
}

bool World::nearestByBruteForce(Ray ray, Hit& hit) const {
    bool found = false;
    for (size_t thing = 0; thing < thingCount(); ++thing) {
        if (!shapeAt(thing).nearestByBruteForce(toLocalFrame(thing, ray), hit)) continue;
        hit.thing = static_cast<int>(thing);
        found = true;
    }
    return found;
}

bool World::blocked(Ray ray, float distance) const {
    return visitLeavesNearestFirst(tree_, ray, distance, [&](uint32_t first, uint32_t count) {
        for (uint32_t i = first; i < first + count; ++i) {
            const uint32_t thing = tree_.itemOrder[i];
            if (shapeAt(thing).blocked(toLocalFrame(thing, ray), distance)) return AfterLeaf::Stop;
        }
        return AfterLeaf::Continue;
    });
}

bool World::blockedByBruteForce(Ray ray, float distance) const {
    for (size_t thing = 0; thing < thingCount(); ++thing) {
        if (shapeAt(thing).blockedByBruteForce(toLocalFrame(thing, ray), distance)) return true;
    }
    return false;
}

bool World::nearestPoint(Ray ray, Found& found, const Placement*& placement) const {
    Hit hit;
    if (!nearest(ray, hit)) return false;
    placement = &placements_[hit.thing];
    describeHit(hit.thing, hit, found);
    return true;
}

bool World::nearestOnThing(Ray localRay, float maxDistance, int thing, Found& found) const {
    Shape::Hit hit;
    hit.distance = maxDistance;
    if (!shapeAt(thing).nearest(localRay, hit)) return false;
    describeHit(thing, hit, found);
    return true;
}

void World::describeHit(int thing, const Shape::Hit& hit, Found& found) const {
    const Shape& shape = shapeAt(thing);
    const std::vector<Corner>& corners = shape.corners();
    const uint32_t* corner = &shape.indices()[hit.triangle * 3];
    found.distance = hit.distance;
    found.thing = thing;
    describeTrianglePoint(corners[corner[0]], corners[corner[1]], corners[corner[2]], hit.u, hit.v, placements_[thing],
                          found);
}

namespace {

float roughnessOfRow(int row) { return static_cast<float>(row) / (kCoatReflectanceRoughnesses - 1); }

float2 averageReflectionOverFacets(float cosine, float roughness) {
    const int kFacets = 1024;
    const float kGoldenRatioFraction = 0.6180339887498949f;
    const float alpha = ggxAlpha(roughness);
    const float nv = max(cosine, 1e-4f);
    const float3 eye = vec3(sqrt(1 - nv * nv), 0, nv);
    double fresnelScale = 0;
    double fresnelBias = 0;
    for (int i = 0; i < kFacets; ++i) {
        const float u = (i + 0.5f) / kFacets;
        const float v = i * kGoldenRatioFraction;
        const float3 halfway = randomVisibleFacetNormal(eye, alpha, vec2(u, v - std::floor(v)));
        const float vh = max(dot(eye, halfway), 0.0f);
        const float nl = 2 * vh * halfway.z - nv;
        if (nl <= 0) continue;
        const float weight =
            smithMaskingShadowingOver4NlNv(nl, nv, alpha * alpha) * 4 * nl * nv / smithMasking(nv, alpha * alpha);
        const float schlick = std::pow(1 - vh, 5.0f);
        fresnelScale += weight * (1 - schlick);
        fresnelBias += weight * schlick;
    }
    return vec2(static_cast<float>(fresnelScale / kFacets), static_cast<float>(fresnelBias / kFacets));
}

float2 averageOverAngles(const std::vector<float2>& table, float roughness) {
    const int kSteps = 256;
    double fresnelScale = 0;
    double fresnelBias = 0;
    for (int i = 0; i < kSteps; ++i) {
        const float cosine = (i + 0.5f) / kSteps;
        const float2 value = coatReflectanceAt(table.data(), cosine, roughness);
        fresnelScale += 2.0 * cosine * value.x / kSteps;
        fresnelBias += 2.0 * cosine * value.y / kSteps;
    }
    return vec2(static_cast<float>(fresnelScale), static_cast<float>(fresnelBias));
}

std::vector<float2> makeCoatReflectanceTable() {
    std::vector<float2> table(kCoatReflectanceRoughnesses * (kCoatReflectanceAngles + 1));
    for (int row = 0; row < kCoatReflectanceRoughnesses; ++row) {
        for (int column = 0; column < kCoatReflectanceAngles; ++column) {
            const float cosine = square(static_cast<float>(column) / (kCoatReflectanceAngles - 1));
            table[row * kCoatReflectanceAngles + column] = averageReflectionOverFacets(cosine, roughnessOfRow(row));
        }
    }
    for (int row = 0; row < kCoatReflectanceRoughnesses; ++row) {
        table[kCoatReflectanceRoughnesses * kCoatReflectanceAngles + row] =
            averageOverAngles(table, roughnessOfRow(row));
    }
    return table;
}

}

const std::vector<float2>& coatReflectanceTable() {
    static const std::vector<float2> table = makeCoatReflectanceTable();
    return table;
}

Softbox makeSoftbox(Vec3 centre, Vec3 halfAcross, Vec3 halfUp, Vec3 radiance, double spotShareOfPower,
                    double spotSigmaOverHalfSize, bool isRound) {
    const double spotPartInsideOneAxis = std::erf(1 / (spotSigmaOverHalfSize * std::sqrt(2.0)));
    Softbox softbox;
    softbox.centre = toFloat(centre);
    softbox.halfAcross = toFloat(halfAcross);
    softbox.halfUp = toFloat(halfUp);
    softbox.front = toFloat(normalize(cross(halfUp, halfAcross)));
    softbox.radiance = toFloat(radiance);
    softbox.spotShareOfPower = static_cast<float>(spotShareOfPower);
    softbox.spotSigmaOverHalfSize = static_cast<float>(spotSigmaOverHalfSize);
    softbox.shareOfSpotOnCloth = static_cast<float>(spotPartInsideOneAxis * spotPartInsideOneAxis);
    softbox.isRound = isRound ? 1.0f : 0.0f;
    return softbox;
}

}
