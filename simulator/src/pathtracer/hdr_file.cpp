#include "hdr_file.h"

#include <array>
#include <cstdio>
#include <fstream>
#include <iterator>

namespace pathtracer {

namespace {

const int kChannels = 4;

struct Bytes {
    const std::string& all;
    size_t next = 0;

    size_t left() const { return all.size() - next; }
    unsigned char take() { return static_cast<unsigned char>(all[next++]); }
};

bool readRunLengthRow(Bytes& bytes, int width, std::vector<unsigned char>& row) {
    const int kLongestRun = 128;
    if (bytes.left() < kChannels) return false;
    const std::array<int, kChannels> start = {bytes.take(), bytes.take(), bytes.take(), bytes.take()};
    if (start[0] != 2 || start[1] != 2 || start[2] * 256 + start[3] != width) return false;
    for (int channel = 0; channel < kChannels; ++channel) {
        for (int x = 0; x < width;) {
            if (bytes.left() < 2) return false;
            const int code = bytes.take();
            const bool isRun = code > kLongestRun;
            const int count = isRun ? code - kLongestRun : code;
            if (count == 0 || x + count > width || bytes.left() < static_cast<size_t>(isRun ? 1 : count)) return false;
            const unsigned char repeated = isRun ? bytes.take() : 0;
            for (int i = 0; i < count; ++i) row[(x + i) * kChannels + channel] = isRun ? repeated : bytes.take();
            x += count;
        }
    }
    return true;
}

float3 colorOf(const unsigned char* rgbe) {
    const int kExponentOffset = 128 + 8;
    if (rgbe[3] == 0) return vec3(0.0f);
    return vec3(rgbe[0], rgbe[1], rgbe[2]) * std::ldexp(1.0f, rgbe[3] - kExponentOffset);
}

}

std::optional<HdrPicture> readHdr(const std::string& path) {
    const int kNarrowestRunLength = 8, kWidestRunLength = 32767, kTallest = 32767;
    std::ifstream file(path, std::ios::binary);
    const std::string all{std::istreambuf_iterator<char>(file), std::istreambuf_iterator<char>()};
    const size_t headerEnd = all.find("\n\n");
    if (all.rfind("#?", 0) != 0 || headerEnd == std::string::npos) return std::nullopt;
    const size_t sizeEnd = all.find('\n', headerEnd + 2);
    if (sizeEnd == std::string::npos) return std::nullopt;
    HdrPicture picture;
    const std::string size = all.substr(headerEnd + 2, sizeEnd - headerEnd - 2);
    if (std::sscanf(size.c_str(), "-Y %d +X %d", &picture.height, &picture.width) != 2) return std::nullopt;
    if (picture.width < kNarrowestRunLength || picture.width > kWidestRunLength || picture.height < 1 ||
        picture.height > kTallest) {
        return std::nullopt;
    }
    Bytes bytes{all, sizeEnd + 1};
    std::vector<unsigned char> row(static_cast<size_t>(picture.width) * kChannels);
    for (int y = 0; y < picture.height; ++y) {
        if (!readRunLengthRow(bytes, picture.width, row)) return std::nullopt;
        for (int x = 0; x < picture.width; ++x) picture.colors.push_back(colorOf(&row[x * kChannels]));
    }
    return picture;
}

}
