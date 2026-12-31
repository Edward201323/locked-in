#pragma once
#include <cstdlib>
#include <io.h>
#define PROT_READ 1
#define MAP_PRIVATE 2
#define MAP_FAILED ((void*)-1)
inline void* mmap(void*, size_t n, int, int, int f, int) { char* p = (char*)malloc(n); size_t a = 0; while (a < n) { int r = ::_read(f, p + a, (unsigned)(n - a)); if (r <= 0) break; a += r; } return a == n ? p : MAP_FAILED; }
inline int munmap(void* p, size_t) { free(p); return 0; }
