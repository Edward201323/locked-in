#pragma once
#ifdef _WIN32
#include <cstdio>
#include <string>
inline FILE* quotedPopen(const char* command, const char* mode) { return _popen(("\"" + std::string(command) + "\"").c_str(), mode); }
#undef popen
#undef pclose
#define popen quotedPopen
#define pclose _pclose
#endif
