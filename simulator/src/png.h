#pragma once

#include <string>
#include <vector>

bool writePng(const std::string& path, int width, int height, const std::vector<unsigned char>& rgb);
