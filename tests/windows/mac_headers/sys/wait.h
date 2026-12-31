#pragma once
inline int fork() { return -1; }
inline int kill(int, int) { return -1; }
inline int waitpid(int, int*, int) { return -1; }
