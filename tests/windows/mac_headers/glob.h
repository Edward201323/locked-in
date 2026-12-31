#pragma once
#include <cstddef>
#include <filesystem>
struct glob_t { size_t gl_pathc; };
#define GLOB_NOSORT 0
inline int glob(const char* p, int, void*, glob_t* g) { std::error_code e; g->gl_pathc = std::filesystem::exists(p, e); return g->gl_pathc ? 0 : 1; }
inline void globfree(glob_t*) {}
