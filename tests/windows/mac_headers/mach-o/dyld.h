#pragma once
#include <cstdint>
#include <cstdlib>
inline int _NSGetExecutablePath(char*, uint32_t*) { return 1; }
