#pragma once

#include <fcntl.h>
#include <io.h>
#include <stdlib.h>

#define F_BARRIERFSYNC 85
#define RENAME_EXCL 4
inline int fcntl(int file, int) { return _commit(file); }
inline int open(const wchar_t* path, int flags) { return _wopen(path, flags | _O_BINARY); }
inline int setenv(const char* name, const char* value, int) { return _putenv_s(name, value); }
inline int unsetenv(const char* name) { return _putenv_s(name, ""); }
int renamex_np(const wchar_t* from, const wchar_t* to, unsigned flags);
