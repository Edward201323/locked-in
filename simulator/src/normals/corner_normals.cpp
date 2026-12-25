#include "corner_normals.h"

namespace normals {

namespace {

const float kNearlyFlatSquaredChord = squaredChordOfDegrees(5);
const float kSameGroupSquaredChord = squaredChordOfDegrees(3);

struct FanTriangle {
    uint32_t corner;
    bool hasExactNormal, isSliver;
    Vec3f normal, nextEdge, previousEdge;
    float doubledArea;
};

class CornerNormals {
public:
    CornerNormals(const Surfaces& surfaces, std::vector<float>& vertices)
        : surfaces_(surfaces), mesh_(surfaces.mesh), vertices_(vertices), isDone_(surfaces.mesh.cornerCount()) {}

    void setAll();

private:
    void setNormal(uint32_t corner, Vec3f normal);

    float smoothLimitSquaredChord(uint32_t faceA, uint32_t faceB) const;
    bool isSmoothAcross(uint32_t edge) const;

    void setFanAround(uint32_t corner);
    uint32_t firstCornerOfFan(uint32_t corner) const;
    void collectFan(uint32_t firstCorner);

    Vec3f averageWeightedForSpheres() const;
    void addNormalOfNearlyFlatPart();

    const FanTriangle& fanAt(size_t i) const { return fan_[i < fan_.size() ? i : i - fan_.size()]; }
    bool isGroupedWithNext(size_t i) const;
    size_t firstOfAGroup() const;
    void setGroups();
    void setGroup(size_t begin, size_t end, Vec3f fanAverage);

    const Surfaces& surfaces_;
    const WeldedMesh& mesh_;
    std::vector<float>& vertices_;
    std::vector<char> isDone_;

    std::vector<FanTriangle> fan_;
    std::vector<Vec3f> knownNormals_;
    bool isFanClosed_ = false;
};

void CornerNormals::setAll() {
    for (uint32_t c = 0; c < mesh_.cornerCount(); ++c) {
        const uint32_t face = surfaces_.faceOfCorner(c);
        if (surfaces_.hasExactNormals(face)) setNormal(c, surfaces_.exactNormal(face, mesh_.position(c)));
    }
    for (uint32_t c = 0; c < mesh_.cornerCount(); ++c) {
        if (!surfaces_.hasExactNormals(surfaces_.faceOfCorner(c)) && !isDone_[c]) setFanAround(c);
    }
}

void CornerNormals::setNormal(uint32_t corner, Vec3f normal) {
    const bool isUsable = dot(normal, normal) > 0.5f;
    if (!isUsable) normal = {0, 0, 1};
    float* vertex = &vertices_[static_cast<size_t>(corner) * 6];
    vertex[3] = normal.x;
    vertex[4] = normal.y;
    vertex[5] = normal.z;
}

float CornerNormals::smoothLimitSquaredChord(uint32_t faceA, uint32_t faceB) const {
    if (surfaces_.hasExactNormals(faceA)) return surfaces_.faces[faceB].blendLimitSquaredChord;
    if (surfaces_.hasExactNormals(faceB)) return surfaces_.faces[faceA].blendLimitSquaredChord;
    return surfaces_.creaseSquaredChord;
}

bool CornerNormals::isSmoothAcross(uint32_t edge) const {
    const float kTangentSquaredChord = squaredChordOfDegrees(2);
    const uint32_t twin = mesh_.twinOfEdge[edge];
    if (twin == kNone) return false;
    const uint32_t a = surfaces_.faceOfCorner(edge);
    const uint32_t b = surfaces_.faceOfCorner(twin);
    const uint32_t cylinder = surfaces_.faces[a].cylinder;
    if (a == b || (cylinder != kNone && cylinder == surfaces_.faces[b].cylinder)) return true;
    if (!surfaces_.hasExactNormals(a) || !surfaces_.hasExactNormals(b)) {
        return surfaces_.squaredChordBetween(a, b) <= smoothLimitSquaredChord(a, b);
    }
    auto areTangentAt = [&](Vec3f position) {
        return squaredChord(surfaces_.exactNormal(a, position), surfaces_.exactNormal(b, position)) < kTangentSquaredChord;
    };
    return areTangentAt(mesh_.position(edge)) && areTangentAt(mesh_.position(nextCorner(edge)));
}

void CornerNormals::setFanAround(uint32_t corner) {
    collectFan(firstCornerOfFan(corner));
    addNormalOfNearlyFlatPart();
    setGroups();
}

uint32_t CornerNormals::firstCornerOfFan(uint32_t corner) const {
    uint32_t first = corner;
    while (isSmoothAcross(first)) {
        const uint32_t before = nextCorner(mesh_.twinOfEdge[first]);
        const bool wentAround = before == corner;
        if (wentAround) break;
        first = before;
    }
    return first;
}

void CornerNormals::collectFan(uint32_t firstCorner) {
    fan_.clear();
    knownNormals_.clear();
    const Vec3f here = mesh_.position(firstCorner);
    bool goesOn = true;
    for (uint32_t c = firstCorner; goesOn && !isDone_[c]; c = mesh_.twinOfEdge[previousCorner(c)]) {
        const uint32_t face = surfaces_.faceOfCorner(c);
        const bool isExact = surfaces_.hasExactNormals(face);
        const Vec3f nextEdge = mesh_.position(nextCorner(c)) - here;
        const Vec3f previousEdge = mesh_.position(previousCorner(c)) - here;
        fan_.push_back({c, isExact, mesh_.isSliver[c / 3] != 0, surfaces_.faces[face].normal, nextEdge, previousEdge,
                        mesh_.doubledAreas[c / 3]});
        if (isExact) knownNormals_.push_back(surfaces_.exactNormal(face, here));
        isDone_[c] = true;
        goesOn = isSmoothAcross(previousCorner(c));
    }
    isFanClosed_ = goesOn && fan_.size() > 2;
}

Vec3f CornerNormals::averageWeightedForSpheres() const {
    Vec3f sum;
    for (const FanTriangle& triangle : fan_) {
        if (triangle.isSliver) continue;
        const Vec3f normal = cross(triangle.nextEdge, triangle.previousEdge);
        const float squaredLengths =
            dot(triangle.nextEdge, triangle.nextEdge) * dot(triangle.previousEdge, triangle.previousEdge);
        sum = sum + triangle.normal * (length(normal) / squaredLengths);
    }
    return normalize(sum);
}

void CornerNormals::addNormalOfNearlyFlatPart() {
    float area = 0;
    Vec3f weightedNormal;
    for (const FanTriangle& triangle : fan_) {
        area += triangle.doubledArea;
        if (!triangle.hasExactNormal) weightedNormal = weightedNormal + triangle.normal * triangle.doubledArea;
    }
    const Vec3f middle = normalize(weightedNormal);

    float flatArea = 0;
    size_t flatCount = 0;
    Vec3f sum;
    for (const FanTriangle& triangle : fan_) {
        const bool isInFlatPart = triangle.doubledArea > 0.01f * area && !triangle.hasExactNormal &&
                                  squaredChord(triangle.normal, middle) < kNearlyFlatSquaredChord;
        if (!isInFlatPart) continue;
        flatArea += triangle.doubledArea;
        ++flatCount;
        if (triangle.isSliver) continue;
        const Vec3f normal = cross(triangle.nextEdge, triangle.previousEdge);
        const float squaredSineOfAngle =
            dot(normal, normal) /
            (dot(triangle.nextEdge, triangle.nextEdge) * dot(triangle.previousEdge, triangle.previousEdge));
        sum = sum + triangle.normal * squaredSineOfAngle;
    }
    if (flatArea <= 0.9f * area || flatCount == fan_.size()) return;

    const Vec3f flatNormal = normalize(sum);
    const bool isAlreadyKnown = std::any_of(knownNormals_.begin(), knownNormals_.end(), [&](Vec3f known) {
        return squaredChord(known, flatNormal) < kNearlyFlatSquaredChord;
    });
    if (!isAlreadyKnown) knownNormals_.push_back(flatNormal);
}

bool CornerNormals::isGroupedWithNext(size_t i) const {
    if (!isFanClosed_ && i + 1 >= fan_.size()) return false;
    const FanTriangle& triangle = fanAt(i);
    const FanTriangle& next = fanAt(i + 1);
    return !triangle.hasExactNormal && !next.hasExactNormal &&
           squaredChord(triangle.normal, next.normal) < kSameGroupSquaredChord;
}

size_t CornerNormals::firstOfAGroup() const {
    const size_t last = fan_.size() - 1;
    if (!isFanClosed_ || !isGroupedWithNext(last)) return 0;
    size_t first = 1;
    while (first < last && isGroupedWithNext(first - 1)) ++first;
    return first;
}

void CornerNormals::setGroups() {
    const Vec3f fanAverage = averageWeightedForSpheres();
    const size_t first = firstOfAGroup();
    const size_t stop = first + fan_.size();
    size_t begin = first;
    while (begin < stop) {
        size_t end = begin + 1;
        if (!fanAt(begin).hasExactNormal) {
            while (end < stop && isGroupedWithNext((end - 1) % fan_.size())) ++end;
            setGroup(begin, end, fanAverage);
        }
        begin = end;
    }
}

void CornerNormals::setGroup(size_t begin, size_t end, Vec3f fanAverage) {
    const size_t count = fan_.size();
    Vec3f weightedNormal;
    float widestSquaredChord = 0;
    for (size_t i = begin; i < end; ++i) {
        const FanTriangle& triangle = fanAt(i);
        weightedNormal = weightedNormal + triangle.normal * triangle.doubledArea;
        const bool hasPrevious = isFanClosed_ || i > 0;
        const bool hasNext = isFanClosed_ || i + 1 < count;
        if (hasPrevious) {
            widestSquaredChord = std::max(widestSquaredChord, squaredChord(triangle.normal, fan_[(i + count - 1) % count].normal));
        }
        if (hasNext) widestSquaredChord = std::max(widestSquaredChord, squaredChord(triangle.normal, fan_[(i + 1) % count].normal));
    }
    const Vec3f groupNormal = normalize(weightedNormal);

    Vec3f result = fanAt(begin).normal;
    if (dot(groupNormal, groupNormal) > 0) result = groupNormal;
    if (dot(fanAverage, fanAverage) > 0) result = fanAverage;
    float nearest = std::min(surfaces_.gentleSquaredChord, widestSquaredChord * 2.5f);
    for (Vec3f known : knownNormals_) {
        const float turn = squaredChord(known, groupNormal);
        if (turn < nearest) {
            nearest = turn;
            result = known;
        }
    }
    for (size_t i = begin; i < end; ++i) setNormal(fanAt(i).corner, result);
}

}

void setCornerNormals(const Surfaces& surfaces, std::vector<float>& vertices) {
    CornerNormals(surfaces, vertices).setAll();
}

}
