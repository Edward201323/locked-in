#include "world.h"

#include <algorithm>
#include <cmath>
#include <map>
#include <tuple>
#include <unordered_map>

namespace pathtracer {

namespace {

// How a ray looks at triangles: turned and sheared so that it runs along z from the origin. Two triangles that share an
// edge then agree on which side of it the ray passes, so none slips through between them (Woop, Benthin and Wald,
// "Watertight Ray/Triangle Intersection").
struct Sheared {
    int x, y, z;
    float byX, byY, byZ;

    explicit Sheared(float3 direction) {
        const float3 size = abs(direction);
        z = size.x > size.y ? (size.x > size.z ? 0 : 2) : (size.y > size.z ? 1 : 2);
        x = (z + 1) % 3, y = (x + 1) % 3;
        if (direction[z] < 0) std::swap(x, y);
        byX = direction[x] / direction[z], byY = direction[y] / direction[z], byZ = 1 / direction[z];
    }
};

bool hits(const Sheared& s, float3 origin, float3 cornerA, float3 cornerB, float3 cornerC, float& away, float& u, float& v) {
    // Fused, a * b - c * d is not exactly -(c * d - a * b), and the two sides of an edge would no longer agree.
#pragma clang fp contract(off)
    const float3 a = cornerA - origin, b = cornerB - origin, c = cornerC - origin;
    const float ax = a[s.x] - s.byX * a[s.z], ay = a[s.y] - s.byY * a[s.z];
    const float bx = b[s.x] - s.byX * b[s.z], by = b[s.y] - s.byY * b[s.z];
    const float cx = c[s.x] - s.byX * c[s.z], cy = c[s.y] - s.byY * c[s.z];
    float ofA = cx * by - cy * bx, ofB = ax * cy - ay * cx, ofC = bx * ay - by * ax;
    if (ofA == 0 || ofB == 0 || ofC == 0) {  // on an edge as far as a float can tell
        ofA = static_cast<float>(static_cast<double>(cx) * by - static_cast<double>(cy) * bx);
        ofB = static_cast<float>(static_cast<double>(ax) * cy - static_cast<double>(ay) * cx);
        ofC = static_cast<float>(static_cast<double>(bx) * ay - static_cast<double>(by) * ax);
    }
    if ((ofA < 0 || ofB < 0 || ofC < 0) && (ofA > 0 || ofB > 0 || ofC > 0)) return false;
    const float all = ofA + ofB + ofC;
    if (all == 0) return false;
    const float t = (ofA * s.byZ * a[s.z] + ofB * s.byZ * b[s.z] + ofC * s.byZ * c[s.z]) / all;
    if (!(t > 0 && t < away)) return false;
    away = t, u = ofB / all, v = ofC / all;
    return true;
}

// Whether every edge is walked as often one way as the other. Corners count as the same if they are in the same place.
bool isClosed(const std::vector<Corner>& corners, const std::vector<uint32_t>& indices) {
    std::map<std::tuple<float, float, float>, uint32_t> places;
    std::vector<uint32_t> placeOf;
    for (const Corner& corner : corners) {
        const float3 p = corner.position;
        placeOf.push_back(places.try_emplace({p.x, p.y, p.z}, static_cast<uint32_t>(places.size())).first->second);
    }
    std::unordered_map<uint64_t, int> walks;
    walks.reserve(indices.size());
    for (size_t i = 0; i < indices.size(); ++i) {
        const uint64_t from = placeOf[indices[i]], to = placeOf[indices[i % 3 == 2 ? i - 2 : i + 1]];
        if (from < to) ++walks[from << 32 | to];
        if (from > to) --walks[to << 32 | from];
    }
    return !indices.empty() && std::all_of(walks.begin(), walks.end(), [](const auto& edge) { return edge.second == 0; });
}

Mat4 inverseOf(const Mat4& m) {
    const Vec3 a{m.at(0, 0), m.at(1, 0), m.at(2, 0)}, b{m.at(0, 1), m.at(1, 1), m.at(2, 1)}, c{m.at(0, 2), m.at(1, 2), m.at(2, 2)};
    const double size = dot(a, cross(b, c));
    const Vec3 rows[3] = {cross(b, c) * (1 / size), cross(c, a) * (1 / size), cross(a, b) * (1 / size)};
    const Vec3 shift{m.at(0, 3), m.at(1, 3), m.at(2, 3)};
    Mat4 out;
    for (int row = 0; row < 3; ++row) {
        out.at(row, 0) = rows[row].x, out.at(row, 1) = rows[row].y, out.at(row, 2) = rows[row].z;
        out.at(row, 3) = -dot(rows[row], shift);
    }
    return out;
}

}

Shape::Shape(const std::vector<float>& vertices, int floatsPerVertex, const std::vector<uint32_t>& indices) {
    corners_.resize(vertices.size() / floatsPerVertex);
    for (size_t i = 0; i < corners_.size(); ++i) {
        const float* v = &vertices[i * floatsPerVertex];
        corners_[i] = {vec3(v[0], v[1], v[2]), vec3(v[3], v[4], v[5]), floatsPerVertex >= 8 ? vec2(v[6], v[7]) : vec2(0, 0)};
    }
    std::vector<Box> boxes;
    for (size_t i = 0; i + 2 < indices.size(); i += 3) {
        const float3 a = corners_[indices[i]].position, b = corners_[indices[i + 1]].position, c = corners_[indices[i + 2]].position;
        if (length(cross(b - a, c - a)) == 0) continue;
        indices_.insert(indices_.end(), {indices[i], indices[i + 1], indices[i + 2]});
        Box box;
        box.add(a), box.add(b), box.add(c);
        boxes.push_back(box);
        box_.add(box);
    }
    closed_ = isClosed(corners_, indices);
    tree_ = buildTree(boxes, 4);
    triangles_.reserve(boxes.size());
    for (uint32_t triangle : tree_.order) {
        const uint32_t* at = &indices_[triangle * 3];
        triangles_.push_back({corners_[at[0]].position, corners_[at[1]].position, corners_[at[2]].position});
    }
}

bool Shape::nearest(Ray ray, Hit& hit) const {
    const Sheared sheared(ray.direction);
    bool any = false;
    walkTree(tree_, ray, hit.away, [&](uint32_t first, uint32_t count) {
        for (uint32_t i = first; i < first + count; ++i) {
            const Triangle& t = triangles_[i];
            if (hits(sheared, ray.origin, t.a, t.b, t.c, hit.away, hit.u, hit.v)) hit.triangle = tree_.order[i], any = true;
        }
        return false;
    });
    return any;
}

bool Shape::blocked(Ray ray, float distance) const {
    const Sheared sheared(ray.direction);
    float u, v;
    return walkTree(tree_, ray, distance, [&](uint32_t first, uint32_t count) {
        for (uint32_t i = first; i < first + count; ++i) {
            const Triangle& t = triangles_[i];
            float away = distance;
            if (hits(sheared, ray.origin, t.a, t.b, t.c, away, u, v)) return true;
        }
        return false;
    });
}

bool Shape::nearestOfAll(Ray ray, Hit& hit) const {
    const Sheared sheared(ray.direction);
    bool any = false;
    for (size_t i = 0; i < triangles_.size(); ++i) {
        const Triangle& t = triangles_[i];
        if (hits(sheared, ray.origin, t.a, t.b, t.c, hit.away, hit.u, hit.v)) hit.triangle = tree_.order[i], any = true;
    }
    return any;
}

bool Shape::blockedByAny(Ray ray, float distance) const {
    Hit hit;
    hit.away = distance;
    return nearestOfAll(ray, hit);
}

World::World() : room{} {}

int World::add(std::shared_ptr<const Shape> shape) {
    shapes_.push_back(std::move(shape));
    return static_cast<int>(shapes_.size()) - 1;
}

void World::place(int shape, const Mat4& toWorld, const Look& look) {
    Placement placement;
    const Mat4 toLocal = inverseOf(toWorld);
    for (int row = 0; row < 3; ++row) {
        for (int column = 0; column < 4; ++column) {
            placement.toWorld[row][column] = static_cast<float>(toWorld.at(row, column));
            placement.toLocal[row][column] = static_cast<float>(toLocal.at(row, column));
        }
    }
    placement.look = look;
    things_.push_back(shape);
    placements_.push_back(placement);
}

void World::finish() {
    std::vector<Box> boxes;
    for (size_t i = 0; i < things_.size(); ++i) {
        const Box& own = shapes_[things_[i]]->box();
        Box box;
        for (int corner = 0; corner < 8; ++corner) {
            const float3 p = vec3(corner & 1 ? own.high.x : own.low.x, corner & 2 ? own.high.y : own.low.y, corner & 4 ? own.high.z : own.low.z);
            box.add(moved(placements_[i].toWorld, p));
        }
        // Turning a box rounds its corners.
        const float room = 1e-6f * (1 + brightest(max(abs(box.low), abs(box.high))));
        box.low -= room, box.high += room;
        boxes.push_back(box);
    }
    tree_ = buildTree(boxes, 1);
}

size_t World::triangleCount() const {
    size_t count = 0;
    for (int shape : things_) count += shapes_[shape]->triangleCount();
    return count;
}

Ray World::inFrameOf(size_t thing, Ray ray) const {
    const Placement& placement = placements_[thing];
    return {moved(placement.toLocal, ray.origin), turned(placement.toLocal, ray.direction)};
}

bool World::nearest(Ray ray, Hit& hit) const {
    bool any = false;
    walkTree(tree_, ray, hit.away, [&](uint32_t first, uint32_t count) {
        for (uint32_t i = first; i < first + count; ++i) {
            const uint32_t thing = tree_.order[i];
            if (shapes_[things_[thing]]->nearest(inFrameOf(thing, ray), hit)) hit.thing = static_cast<int>(thing), any = true;
        }
        return false;
    });
    return any;
}

bool World::nearestOfAll(Ray ray, Hit& hit) const {
    bool any = false;
    for (size_t thing = 0; thing < things_.size(); ++thing) {
        if (shapes_[things_[thing]]->nearestOfAll(inFrameOf(thing, ray), hit)) hit.thing = static_cast<int>(thing), any = true;
    }
    return any;
}

bool World::blocked(Ray ray, float distance) const {
    return walkTree(tree_, ray, distance, [&](uint32_t first, uint32_t count) {
        for (uint32_t i = first; i < first + count; ++i) {
            const uint32_t thing = tree_.order[i];
            if (shapes_[things_[thing]]->blocked(inFrameOf(thing, ray), distance)) return true;
        }
        return false;
    });
}

bool World::blockedByAny(Ray ray, float distance) const {
    for (size_t thing = 0; thing < things_.size(); ++thing) {
        if (shapes_[things_[thing]]->blockedByAny(inFrameOf(thing, ray), distance)) return true;
    }
    return false;
}

bool World::nearest(Ray ray, Found& found, const Placement*& placement) const {
    Hit hit;
    if (!nearest(ray, hit)) return false;
    placement = &placements_[hit.thing];
    fill(hit.thing, hit, found);
    return true;
}

bool World::leaves(Ray ray, float distance, int thing, Found& found) const {
    Shape::Hit hit;
    hit.away = distance;
    if (!shapes_[things_[thing]]->nearest(ray, hit)) return false;
    fill(thing, hit, found);
    return true;
}

void World::fill(int thing, const Shape::Hit& hit, Found& found) const {
    const Shape& shape = *shapes_[things_[thing]];
    const uint32_t* at = &shape.indices()[hit.triangle * 3];
    found.away = hit.away, found.thing = thing;
    foundOn(shape.corners()[at[0]], shape.corners()[at[1]], shape.corners()[at[2]], hit.u, hit.v, placements_[thing], found);
}

const std::vector<float2>& glossTable() {
    static const std::vector<float2> table = [] {
        const int kFacets = 1024, kSteps = 256;
        std::vector<float2> all(kGlossRoughnesses * (kGlossAngles + 1));
        // For one angle and roughness, the average over facets picked as directionFrom() does.
        auto at = [](float cosine, float roughness) {
            const float alpha = alphaOf(roughness), nv = max(cosine, 1e-4f);
            const float3 eye = vec3(sqrt(1 - nv * nv), 0, nv);
            double whole = 0, rim = 0;
            for (int i = 0; i < kFacets; ++i) {
                const float u = (i + 0.5f) / kFacets;
                float v = i * 0.6180339887498949f;
                const float3 h = visibleFacet(eye, alpha, u, v - std::floor(v));
                const float vh = max(dot(eye, h), 0.0f), nl = 2 * vh * h.z - nv;
                if (nl <= 0) continue;
                // Smith's term for both ways over the one for the way to the viewer is what is left of each facet's weight.
                const float weight = smithBoth(nl, nv, alpha * alpha) * 4 * nl * nv / smithOne(nv, alpha * alpha);
                const float away = std::pow(1 - vh, 5.0f);
                whole += weight * (1 - away), rim += weight * away;
            }
            return vec2(static_cast<float>(whole / kFacets), static_cast<float>(rim / kFacets));
        };
        for (int row = 0; row < kGlossRoughnesses; ++row) {
            const float roughness = static_cast<float>(row) / (kGlossRoughnesses - 1);
            for (int column = 0; column < kGlossAngles; ++column) {
                all[row * kGlossAngles + column] = at(square(static_cast<float>(column) / (kGlossAngles - 1)), roughness);
            }
        }
        // The averages are those of the table as it is read, not of the exact curve, so that no light gets lost in between.
        for (int row = 0; row < kGlossRoughnesses; ++row) {
            const float roughness = static_cast<float>(row) / (kGlossRoughnesses - 1);
            double x = 0, y = 0;
            for (int i = 0; i < kSteps; ++i) {
                const float cosine = (i + 0.5f) / kSteps;
                const float2 value = glossAt(all.data(), cosine, roughness);
                x += 2.0 * cosine * value.x / kSteps, y += 2.0 * cosine * value.y / kSteps;
            }
            all[kGlossRoughnesses * kGlossAngles + row] = vec2(static_cast<float>(x), static_cast<float>(y));
        }
        return all;
    }();
    return table;
}

Softbox makeSoftbox(Vec3 centre, Vec3 across, Vec3 up, Vec3 radiance, double lamp, double spread) {
    const double inside = std::erf(1 / (spread * std::sqrt(2.0)));  // of the spot, across or up
    const Vec3 front = normalize(cross(up, across));
    return {toFloat(centre), toFloat(across), toFloat(up), toFloat(front), toFloat(radiance), static_cast<float>(lamp), static_cast<float>(spread),
            static_cast<float>(inside * inside)};
}

}
