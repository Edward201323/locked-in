#pragma once

#include <cstddef>

#define PROT_READ 1
#define MAP_PRIVATE 2
#define MAP_FAILED (reinterpret_cast<void*>(-1))
inline void* mmap(void*, size_t, int, int, int, long) { return MAP_FAILED; }
inline int munmap(void*, size_t) { return 0; }
