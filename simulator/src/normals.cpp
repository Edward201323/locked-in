#include <algorithm>

#include "normals/bent_pipes.h"
#include "normals/corner_normals.h"
#include "normals/cylinders.h"
#include "normals/surfaces.h"
#include "normals/welded_mesh.h"
#include "stl.h"

void smoothNormals(Mesh& mesh, double creaseDegrees) {
    using namespace normals;
    const double kMostCreaseDegreesBeforeBoxesLookRound = 45;
    const size_t kFloatsPerTriangle = 18;
    if (mesh.vertices.size() < kFloatsPerTriangle) return;

    const WeldedMesh welded(mesh.vertices);
    Surfaces surfaces(welded, static_cast<float>(std::min(creaseDegrees, kMostCreaseDegreesBeforeBoxesLookRound)));
    const int kPassesForFacesFoldedOntoEachOther = 2;
    for (int pass = 0; pass < kPassesForFacesFoldedOntoEachOther; ++pass) straightenFoldedNarrowFaces(surfaces);
    findCylinders(surfaces);
    releaseSegmentsOfBentPipes(surfaces);
    markFlatFaces(surfaces);
    setBlendLimits(surfaces);
    setCornerNormals(surfaces, mesh.vertices);
}
