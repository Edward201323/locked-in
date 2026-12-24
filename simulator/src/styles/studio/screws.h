#pragma once

#include "geometry.h"

namespace studio {

// The heads of the screws that hold a printed part, in the part's own frame. The model leaves them out, but the real
// arm shows them in every photograph. Empty for a part that has none.
IndexedMesh makeScrews(const Mesh& part);

}
