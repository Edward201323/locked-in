#pragma once

#include <string>

#include "upload.h"

namespace studio {

class OpennessBaker {
public:
    bool init(std::string& error);
    void bakeIntoAttribute(const IndexedMesh& mesh, Vec3 low, Vec3 high);

private:
    void drawDepth(const IndexedMesh& mesh, const Mat4& view) const;
    void addVisibleFrom(Vec3 toward, const IndexedMesh& mesh, const Mat4& view, double radius,
                        unsigned int sumsTarget) const;

    unsigned int depthProgram_ = 0;
    unsigned int gatherProgram_ = 0;
    unsigned int depthTexture_ = 0;
    unsigned int depthTarget_ = 0;
};

}
