#pragma once

#include <string>

#include "geometry.h"

namespace studio {

// Works out how open every corner of a part is: 1 for one that sees everything in front of it, near 0 for one at the
// bottom of a hole. That does not change when the arm moves, so it is done once, and it is exact where the shadow maps
// are too coarse to see into a screw hole.
class OpennessBaker {
public:
    bool init(std::string& error);
    // Adds the result to the mesh as its vertex attribute 3. The part lies between `low` and `high`.
    void bake(const IndexedMesh& mesh, Vec3 low, Vec3 high);

private:
    unsigned int depthProgram_ = 0, gatherProgram_ = 0;
    unsigned int depthTexture_ = 0, depthTarget_ = 0;
};

}
