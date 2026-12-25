#pragma once

#include "geometry.h"

namespace studio {

// The heads of the screws that hold a printed part, in the part's own frame. The model leaves them out, but the real
// arm shows them in every photograph. Empty for a part that has none. A vertex adds three floats, its tag: where it is on
// the head, from -1 to 1, and a 1.
MeshData makeScrews(const Mesh& part);

}
