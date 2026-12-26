#pragma once

#include <string>

#include "upload.h"

namespace studio {

// What is seen of a mesh from the directions looked from so far.
struct OpennessSums {
    unsigned int texture = 0, target = 0;
    Vec3 centre;
    double radius = 0;
    int directionsDone = 0;
};
void deleteSums(OpennessSums& sums);

class OpennessBaker {
public:
    bool init(std::string& error);
    void bakeIntoAttribute(IndexedMesh& mesh, Vec3 low, Vec3 high) const;

    // The same over several frames, as the graphics chip may take seconds for a mesh from a file.
    OpennessSums begin(const IndexedMesh& mesh, Vec3 low, Vec3 high) const;
    bool isDoneWithin(double milliseconds, IndexedMesh& mesh, OpennessSums& sums) const;

private:
    void addDirection(const IndexedMesh& mesh, OpennessSums& sums) const;
    void finish(IndexedMesh& mesh, OpennessSums& sums) const;
    void drawDepth(const IndexedMesh& mesh, const Mat4& view) const;
    void addVisibleFrom(Vec3 toward, const IndexedMesh& mesh, const Mat4& view, double radius,
                        unsigned int sumsTarget) const;

    unsigned int depthProgram_ = 0;
    unsigned int gatherProgram_ = 0;
    unsigned int depthTexture_ = 0;
    unsigned int depthTarget_ = 0;
};

}
