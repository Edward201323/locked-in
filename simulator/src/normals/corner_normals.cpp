#include "corner_normals.h"

#include <optional>

#include "stl.h"

namespace normals {

namespace {

const float kSquaredChordOf5Degrees = squaredChordOfDegrees(5);

struct FanTriangle {
    uint32_t corner;
    bool hasExactNormal, isSliver;
    Vec3f faceNormal, nextEdge, previousEdge;
    float doubledArea;

    float squaredEdgeLengths() const { return dot(nextEdge, nextEdge) * dot(previousEdge, previousEdge); }
    float weightByMaxsMethod() const { return length(cross(nextEdge, previousEdge)) / squaredEdgeLengths(); }
    float squaredSineOfAngle() const {
        const Vec3f normalTimesSine = cross(nextEdge, previousEdge);
        return dot(normalTimesSine, normalTimesSine) / squaredEdgeLengths();
    }
};

class CornerNormals {
public:
    CornerNormals(const Surfaces& surfaces, std::vector<float>& vertices)
        : surfaces_(surfaces), mesh_(surfaces.mesh), vertices_(vertices), isDone_(surfaces.mesh.cornerCount()) {}

    void setAll();

private:
    void setNormal(uint32_t corner, Vec3f normal);
    void setNormalsAround(uint32_t corner);

    float smoothLimitSquaredChord(uint32_t faceA, uint32_t faceB) const;
    bool isSmoothAcross(uint32_t edge) const;

    uint32_t firstCornerOfFan(uint32_t corner) const;
    void collectFan(uint32_t firstCorner);
    FanTriangle fanTriangleAt(uint32_t corner) const;
    const FanTriangle& fanAt(size_t i) const { return fan_[i < fan_.size() ? i : i - fan_.size()]; }

    void listNormalsToSnapTo();
    std::optional<Vec3f> normalOfNearlyFlatPart() const;
    std::optional<Vec3f> averageNormalByMaxsMethod() const;

    bool isInSameGroupAsNext(size_t i) const;
    size_t startOfAGroup() const;
    void setNormalsOfGroups(std::optional<Vec3f> fanAverage);
    Vec3f normalOfGroup(size_t begin, size_t end, std::optional<Vec3f> fanAverage) const;
    float widestSquaredChordAtGroup(size_t begin, size_t end) const;
    std::optional<Vec3f> nearestNormalToSnapTo(Vec3f normal, float limitSquaredChord) const;

    const Surfaces& surfaces_;
    const WeldedMesh& mesh_;
    std::vector<float>& vertices_;
    std::vector<char> isDone_;

    std::vector<FanTriangle> fan_;
    bool isFanClosed_ = false;
    std::vector<Vec3f> normalsToSnapTo_;
};

void CornerNormals::setAll() {
    std::vector<uint32_t> curvedTriangles;
    for (uint32_t triangle = 0; triangle < mesh_.triangleCount(); ++triangle) {
        const uint32_t face = surfaces_.faceOfTriangle[triangle];
        if (!surfaces_.hasExactNormals(face)) {
            curvedTriangles.push_back(triangle);
            continue;
        }
        for (uint32_t c = triangle * 3; c < triangle * 3 + 3; ++c) {
            setNormal(c, surfaces_.exactNormal(face, mesh_.position(c)));
        }
    }
    for (uint32_t triangle : curvedTriangles) {
        for (uint32_t c = triangle * 3; c < triangle * 3 + 3; ++c) {
            if (!isDone_[c]) setNormalsAround(c);
        }
    }
}

void CornerNormals::setNormalsAround(uint32_t corner) {
    collectFan(firstCornerOfFan(corner));
    listNormalsToSnapTo();
    const std::optional<Vec3f> fanAverage = averageNormalByMaxsMethod();
    if (fanAverage && normalsToSnapTo_.empty()) {
        for (const FanTriangle& triangle : fan_) setNormal(triangle.corner, *fanAverage);
    } else {
        setNormalsOfGroups(fanAverage);
    }
}

void CornerNormals::setNormal(uint32_t corner, Vec3f normal) {
    const bool isUsable = dot(normal, normal) > 0.5f;
    if (!isUsable) normal = {0, 0, 1};
    float* const cornerNormal = &vertices_[corner * kFloatsPerVertex + kFloatsBeforeNormal];
    cornerNormal[0] = normal.x;
    cornerNormal[1] = normal.y;
    cornerNormal[2] = normal.z;
}

float CornerNormals::smoothLimitSquaredChord(uint32_t faceA, uint32_t faceB) const {
    if (surfaces_.hasExactNormals(faceA)) return surfaces_.faces[faceB].blendLimitSquaredChord;
    if (surfaces_.hasExactNormals(faceB)) return surfaces_.faces[faceA].blendLimitSquaredChord;
    return surfaces_.creaseSquaredChord;
}

bool CornerNormals::isSmoothAcross(uint32_t edge) const {
    const float kSquaredChordOf2Degrees = squaredChordOfDegrees(2);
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
        const Vec3f normalA = surfaces_.exactNormal(a, position);
        const Vec3f normalB = surfaces_.exactNormal(b, position);
        return squaredChord(normalA, normalB) < kSquaredChordOf2Degrees;
    };
    return areTangentAt(mesh_.position(edge)) && areTangentAt(mesh_.position(nextCorner(edge)));
}

uint32_t CornerNormals::firstCornerOfFan(uint32_t corner) const {
    uint32_t first = corner;
    while (isSmoothAcross(first)) {
        const uint32_t before = mesh_.previousAroundPoint(first);
        const bool wentAround = before == corner;
        if (wentAround) break;
        first = before;
    }
    return first;
}

void CornerNormals::collectFan(uint32_t firstCorner) {
    fan_.clear();
    uint32_t corner = firstCorner;
    bool goesOn = true;
    bool wentAround = false;
    while (goesOn && !wentAround) {
        fan_.push_back(fanTriangleAt(corner));
        isDone_[corner] = true;
        goesOn = isSmoothAcross(previousCorner(corner));
        corner = mesh_.nextAroundPoint(corner);
        wentAround = corner == firstCorner;
    }
    isFanClosed_ = goesOn && fan_.size() > 2;
}

FanTriangle CornerNormals::fanTriangleAt(uint32_t corner) const {
    const uint32_t face = surfaces_.faceOfCorner(corner);
    const Vec3f here = mesh_.position(corner);
    FanTriangle triangle;
    triangle.corner = corner;
    triangle.hasExactNormal = surfaces_.hasExactNormals(face);
    triangle.isSliver = mesh_.isSliver[corner / 3];
    triangle.faceNormal = surfaces_.faces[face].normal;
    triangle.nextEdge = mesh_.position(nextCorner(corner)) - here;
    triangle.previousEdge = mesh_.position(previousCorner(corner)) - here;
    triangle.doubledArea = mesh_.doubledAreas[corner / 3];
    return triangle;
}

void CornerNormals::listNormalsToSnapTo() {
    normalsToSnapTo_.clear();
    for (const FanTriangle& triangle : fan_) {
        if (!triangle.hasExactNormal) continue;
        const uint32_t face = surfaces_.faceOfCorner(triangle.corner);
        normalsToSnapTo_.push_back(surfaces_.exactNormal(face, mesh_.position(triangle.corner)));
    }
    const std::optional<Vec3f> flatNormal = normalOfNearlyFlatPart();
    if (flatNormal && !nearestNormalToSnapTo(*flatNormal, kSquaredChordOf5Degrees)) {
        normalsToSnapTo_.push_back(*flatNormal);
    }
}

std::optional<Vec3f> CornerNormals::normalOfNearlyFlatPart() const {
    const float kLeastShareOfTriangle = 0.01f;
    const float kLeastShareOfFlatPart = 0.9f;
    float doubledArea = 0;
    Vec3f weightedNormal;
    for (const FanTriangle& triangle : fan_) {
        doubledArea += triangle.doubledArea;
        if (!triangle.hasExactNormal) weightedNormal = weightedNormal + triangle.faceNormal * triangle.doubledArea;
    }
    const Vec3f averageNormal = normalize(weightedNormal);

    auto isInFlatPart = [&](const FanTriangle& triangle) {
        return triangle.doubledArea > kLeastShareOfTriangle * doubledArea && !triangle.hasExactNormal &&
               squaredChord(triangle.faceNormal, averageNormal) < kSquaredChordOf5Degrees;
    };
    float doubledFlatArea = 0;
    size_t flatCount = 0;
    for (const FanTriangle& triangle : fan_) {
        if (!isInFlatPart(triangle)) continue;
        doubledFlatArea += triangle.doubledArea;
        ++flatCount;
    }
    const bool isNearlyWholeFan = doubledFlatArea > kLeastShareOfFlatPart * doubledArea && flatCount < fan_.size();
    if (!isNearlyWholeFan) return std::nullopt;

    Vec3f sum;
    for (const FanTriangle& triangle : fan_) {
        if (triangle.isSliver || !isInFlatPart(triangle)) continue;
        sum = sum + triangle.faceNormal * triangle.squaredSineOfAngle();
    }
    return normalize(sum);
}

std::optional<Vec3f> CornerNormals::averageNormalByMaxsMethod() const {
    Vec3f sum;
    for (const FanTriangle& triangle : fan_) {
        if (!triangle.isSliver) sum = sum + triangle.faceNormal * triangle.weightByMaxsMethod();
    }
    const Vec3f average = normalize(sum);
    if (dot(average, average) > 0) return average;
    return std::nullopt;
}

bool CornerNormals::isInSameGroupAsNext(size_t i) const {
    const float kSquaredChordOf3Degrees = squaredChordOfDegrees(3);
    if (!isFanClosed_ && i + 1 >= fan_.size()) return false;
    const FanTriangle& triangle = fanAt(i);
    const FanTriangle& next = fanAt(i + 1);
    return !triangle.hasExactNormal && !next.hasExactNormal &&
           squaredChord(triangle.faceNormal, next.faceNormal) < kSquaredChordOf3Degrees;
}

size_t CornerNormals::startOfAGroup() const {
    const size_t last = fan_.size() - 1;
    if (!isFanClosed_ || !isInSameGroupAsNext(last)) return 0;
    size_t start = 1;
    while (start < last && isInSameGroupAsNext(start - 1)) ++start;
    return start;
}

void CornerNormals::setNormalsOfGroups(std::optional<Vec3f> fanAverage) {
    const size_t start = startOfAGroup();
    const size_t stop = start + fan_.size();
    size_t begin = start;
    while (begin < stop) {
        size_t end = begin + 1;
        while (end < stop && isInSameGroupAsNext(end - 1)) ++end;
        if (!fanAt(begin).hasExactNormal) {
            const Vec3f normal = normalOfGroup(begin, end, fanAverage);
            for (size_t i = begin; i < end; ++i) setNormal(fanAt(i).corner, normal);
        }
        begin = end;
    }
}

Vec3f CornerNormals::normalOfGroup(size_t begin, size_t end, std::optional<Vec3f> fanAverage) const {
    const float kSnapLimitOverWidestTurn = 2.5f;
    Vec3f weightedNormal;
    for (size_t i = begin; i < end; ++i) weightedNormal = weightedNormal + fanAt(i).faceNormal * fanAt(i).doubledArea;
    const Vec3f groupNormal = normalize(weightedNormal);

    const float widestTurn = widestSquaredChordAtGroup(begin, end);
    const float snapLimit = std::min(surfaces_.gentleSquaredChord, widestTurn * kSnapLimitOverWidestTurn);
    const std::optional<Vec3f> snapped = nearestNormalToSnapTo(groupNormal, snapLimit);
    if (snapped) return *snapped;
    if (fanAverage) return *fanAverage;
    if (dot(groupNormal, groupNormal) > 0) return groupNormal;
    return fanAt(begin).faceNormal;
}

float CornerNormals::widestSquaredChordAtGroup(size_t begin, size_t end) const {
    float widest = 0;
    for (size_t i = begin; i <= end; ++i) {
        const bool hasBothSides = isFanClosed_ || (i > 0 && i < fan_.size());
        if (!hasBothSides) continue;
        const Vec3f before = fanAt(i == 0 ? fan_.size() - 1 : i - 1).faceNormal;
        widest = std::max(widest, squaredChord(before, fanAt(i).faceNormal));
    }
    return widest;
}

std::optional<Vec3f> CornerNormals::nearestNormalToSnapTo(Vec3f normal, float limitSquaredChord) const {
    std::optional<Vec3f> nearest;
    float nearestSquaredChord = limitSquaredChord;
    for (Vec3f candidate : normalsToSnapTo_) {
        const float distance = squaredChord(candidate, normal);
        if (distance < nearestSquaredChord) {
            nearestSquaredChord = distance;
            nearest = candidate;
        }
    }
    return nearest;
}

}

void setCornerNormals(const Surfaces& surfaces, std::vector<float>& vertices) {
    CornerNormals(surfaces, vertices).setAll();
}

}
