// Stands in for simulator/src/normalstore.cpp, which maps a file with a call that Windows lacks. The store only saves the
// graphics the work of smoothing. Without it nothing is found, and the shapes of the parts are the same.
#include "normalstore.h"

NormalStore::~NormalStore() = default;
StoredNormals NormalStore::find(uint64_t, size_t) const { return {}; }
