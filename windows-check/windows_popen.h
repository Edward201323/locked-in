// Put before the tests by CMakeLists.txt. Windows takes the first and the last quote off a command that has more than two,
// so one more pair goes around it.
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
