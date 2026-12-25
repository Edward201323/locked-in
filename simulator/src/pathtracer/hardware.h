#pragma once

#include "../styles/studio/geometry.h"

namespace pathtracer {

// The heads of the screws that hold a printed part, in the part's own frame, as they are: rounded, with a cross cut into them that has
// a floor and walls, and standing on the bottom of their holes. Empty for a part that has none.
//
// Studio has simpler ones (makeScrews in screws.h), with a cross that is only painted on. Its picture stays as it is.
studio::MeshData makeScrewHeads(const Mesh& part);

}
