#include "normals.h"

#include <algorithm>

#include "normals/bent_pipes.h"
#include "normals/corner_normals.h"
#include "normals/cylinders.h"
#include "normals/surfaces.h"
#include "normals/welded_mesh.h"

void smoothNormals(Mesh& mesh, double creaseDegrees) {
    using namespace normals;
    const double kBoxSafeCreaseDegrees = 45;
    if (mesh.triangleCount() == 0) return;

    const WeldedMesh welded(mesh.vertices);
    Surfaces surfaces(welded, static_cast<float>(std::min(creaseDegrees, kBoxSafeCreaseDegrees)));
    const int kStraighteningPasses = 2;
    for (int pass = 0; pass < kStraighteningPasses; ++pass) straightenFoldedNarrowFaces(surfaces);
    findCylinders(surfaces);
    releaseSegmentsOfBentPipes(surfaces);
    markFlatFaces(surfaces);
    setBlendLimits(surfaces);
    setCornerNormals(surfaces, mesh.vertices);
}
