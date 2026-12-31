#pragma once
#include <cerrno>
#include <cstdio>
#include <cstdlib>
#include <ctime>
#include <filesystem>
#include <string>
#include <fcntl.h>
#include <io.h>
#include <unistd.h>
inline struct tm* so_localtime(const time_t* t, struct tm* o) { return localtime_s(o, t) ? nullptr : o; }
#define localtime_r so_localtime
inline int setenv(const char* n, const char* v, int) { return _putenv_s(n, v); }
inline int unsetenv(const char* n) { return _putenv_s(n, ""); }
#define SIGKILL 9
#define RENAME_EXCL 4
int renamex_np(const wchar_t* from, const wchar_t* to, unsigned);
#ifndef SIGPIPE
#define SIGPIPE 13
#endif
#define F_FULLFSYNC 51
#define F_BARRIERFSYNC 85
inline int fcntl(int f, int, ...) { return _commit(f); }
inline FILE* popenAsOnAMac(const char* command, const char* mode) { return _popen(("\"" + std::string(command) + "\"").c_str(), mode); }
#undef popen
#undef pclose
#define popen popenAsOnAMac
#define pclose _pclose
_LIBCPP_BEGIN_NAMESPACE_FILESYSTEM
void resizeFileOfAnySize(const path& file, uintmax_t size);
_LIBCPP_END_NAMESPACE_FILESYSTEM
#define resize_file resizeFileOfAnySize
extern "C" double glfwGetTime(void);
