#include "normalstore.h"

NormalStore::~NormalStore() = default;
StoredNormals NormalStore::find(uint64_t, size_t) const { return {}; }
