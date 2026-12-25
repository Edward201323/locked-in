#pragma once

#include <string>

// `meshes`: the folder with the arm's parts, or nothing. `broken`: engines with known mistakes instead of the real ones, each of which has to fail.
void testEngines(const std::string& meshes, bool broken);
