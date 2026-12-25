#include "stl.h"

#include "normalstore.h"

#include <algorithm>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <sstream>

namespace {

Vec3 facing(const Vec3 corners[3], const Vec3& fileNormal) {
    const Vec3 normal = cross(corners[1] - corners[0], corners[2] - corners[0]);
    return length(normal) > 0 ? normalize(normal) : normalize(fileNormal);
}

void grow(Mesh& mesh, const Vec3& p) {
    mesh.low = {std::min(mesh.low.x, p.x), std::min(mesh.low.y, p.y), std::min(mesh.low.z, p.z)};
    mesh.high = {std::max(mesh.high.x, p.x), std::max(mesh.high.y, p.y), std::max(mesh.high.z, p.z)};
}

void addTriangle(Mesh& mesh, const Vec3 corners[3], const Vec3& fileNormal) {
    const Vec3 normal = facing(corners, fileNormal);
    for (int i = 0; i < 3; ++i) {
        const Vec3& p = corners[i];
        if (mesh.vertices.empty()) mesh.low = mesh.high = p;
        grow(mesh, p);
        for (double value : {p.x, p.y, p.z, normal.x, normal.y, normal.z}) {
            mesh.vertices.push_back(static_cast<float>(value));
        }
    }
}

float readFloat(const char* bytes) {
    float value;
    std::memcpy(&value, bytes, sizeof value);
    return value;
}

Vec3 readVec3(const char* bytes) {
    return {readFloat(bytes), readFloat(bytes + 4), readFloat(bytes + 8)};
}

const size_t kHeaderBytes = 84, kTriangleBytes = 50;

// `addNormals` gets a triangle's number and record and the place of its first corner, and writes the normals of all three.
template <typename AddNormals>
void parseBinary(const std::string& data, uint32_t count, Mesh& mesh, AddNormals addNormals) {
    if (!count) return;
    mesh.vertices.resize(static_cast<size_t>(count) * 18);
    float low[3], high[3];
    std::memcpy(low, data.data() + kHeaderBytes + 12, sizeof low);
    std::memcpy(high, low, sizeof high);
    float* out = mesh.vertices.data();
    for (uint32_t i = 0; i < count; ++i, out += 18) {
        const char* const record = data.data() + kHeaderBytes + i * kTriangleBytes;
        float p[9];
        std::memcpy(p, record + 12, sizeof p);
        for (int k = 0; k < 3; ++k) {
            for (int a = 0; a < 3; ++a) low[a] = std::min(low[a], p[k * 3 + a]), high[a] = std::max(high[a], p[k * 3 + a]);
            std::memcpy(out + k * 6, p + k * 3, 12);
        }
        addNormals(i, record, out);
    }
    mesh.low = {low[0], low[1], low[2]}, mesh.high = {high[0], high[1], high[2]};
}

bool parseAscii(const std::string& data, Mesh& mesh) {
    std::istringstream in(data);
    std::string word;
    Vec3 normal, corners[3];
    int corner = 0;
    while (in >> word) {
        if (word == "normal") {
            in >> normal.x >> normal.y >> normal.z;
        } else if (word == "vertex") {
            in >> corners[corner].x >> corners[corner].y >> corners[corner].z;
            if (++corner == 3) {
                addTriangle(mesh, corners, normal);
                corner = 0;
            }
        }
        if (!in) return false;
    }
    return corner == 0;
}

}

bool loadStl(const std::string& path, Mesh& mesh, std::string& error, const NormalStore* store, bool* smooth) {
    if (smooth) *smooth = false;
    std::ifstream file(path, std::ios::binary);
    if (!file) {
        error = "cannot open " + path;
        return false;
    }
    std::error_code failed;
    const uintmax_t size = std::filesystem::file_size(path, failed);
    std::string data(failed ? 0 : static_cast<size_t>(size), '\0');
    file.read(&data[0], static_cast<std::streamsize>(data.size()));
    data.resize(static_cast<size_t>(file.gcount()));
    mesh = Mesh();
    mesh.fingerprint = fingerprint(data.data(), data.size());

    auto stored = [&](size_t triangles) {
        const NormalStore::Normals ready = store ? store->find(mesh.fingerprint, triangles * 3) : NormalStore::Normals();
        if (smooth) *smooth = ready.numbers2 || ready.numbers4;
        return ready;
    };
    uint32_t count = 0;
    if (data.size() >= kHeaderBytes) std::memcpy(&count, data.data() + 80, sizeof count);
    if (data.size() >= kHeaderBytes && data.size() == kHeaderBytes + count * kTriangleBytes) {
        const NormalStore::Normals ready = stored(count);
        if (ready.numbers2) {
            parseBinary(data, count, mesh, [&](uint32_t i, const char*, float* out) { ready.copy(ready.numbers2, i, out); });
        } else if (ready.numbers4) {
            parseBinary(data, count, mesh, [&](uint32_t i, const char*, float* out) { ready.copy(ready.numbers4, i, out); });
        } else {
            parseBinary(data, count, mesh, [](uint32_t, const char* record, float* out) {
                const Vec3 corners[3] = {readVec3(record + 12), readVec3(record + 24), readVec3(record + 36)};
                const Vec3 normal = facing(corners, readVec3(record));
                for (int k = 0; k < 3; ++k) {
                    out[k * 6 + 3] = static_cast<float>(normal.x), out[k * 6 + 4] = static_cast<float>(normal.y), out[k * 6 + 5] = static_cast<float>(normal.z);
                }
            });
        }
    } else if (data.compare(0, 5, "solid") != 0 || !parseAscii(data, mesh)) {
        error = path + " is not a valid STL file";
        return false;
    } else {
        const NormalStore::Normals ready = stored(mesh.triangleCount());
        for (size_t i = 0; i < mesh.triangleCount(); ++i) {
            if (ready.numbers2) ready.copy(ready.numbers2, i, &mesh.vertices[i * 18]);
            if (ready.numbers4) ready.copy(ready.numbers4, i, &mesh.vertices[i * 18]);
        }
    }
    if (mesh.vertices.empty()) {
        error = path + " has no triangles";
        return false;
    }
    return true;
}

uint64_t fingerprint(const char* data, size_t size) {
    // Eight numbers side by side, which the processor can work on at the same time.
    const uint64_t kOdd = 0x9e3779b97f4a7c15ull;
    uint64_t lanes[8] = {1, 2, 3, 4, 5, 6, 7, 8}, words[8];
    auto turn = [](uint64_t x, int by) { return x << by | x >> (64 - by); };
    size_t at = 0;
    for (; at + sizeof words <= size; at += sizeof words) {
        std::memcpy(words, data + at, sizeof words);
        for (int i = 0; i < 8; ++i) lanes[i] = (turn(lanes[i], 29) ^ words[i]) * kOdd;
    }
    std::memset(words, 0, sizeof words);
    if (size > at) std::memcpy(words, data + at, size - at);
    uint64_t sum = size;
    for (int i = 0; i < 8; ++i) {
        lanes[i] = (turn(lanes[i], 29) ^ words[i]) * kOdd;
        sum = (turn(sum, 23) ^ lanes[i] ^ lanes[i] >> 32) * kOdd;
    }
    return sum ^ sum >> 29;
}

std::vector<Vec3> outermostPoints(const Mesh& mesh, int directions) {
    const double kPi = 3.14159265358979323846;
    std::vector<Vec3> ways;
    for (int i = 0; i < directions; ++i) {
        const double z = 1 - 2 * (i + 0.5) / directions, r = std::sqrt(1 - z * z), turn = i * kPi * (3 - std::sqrt(5.0));
        ways.push_back({r * std::cos(turn), r * std::sin(turn), z});
    }
    std::vector<size_t> furthest(ways.size(), 0);
    std::vector<double> reach(ways.size(), -1e300);
    const size_t count = mesh.vertices.size() / 6;
    for (size_t v = 0; v < count; ++v) {
        const Vec3 p{mesh.vertices[v * 6], mesh.vertices[v * 6 + 1], mesh.vertices[v * 6 + 2]};
        for (size_t w = 0; w < ways.size(); ++w) {
            const double along = dot(p, ways[w]);
            if (along > reach[w]) reach[w] = along, furthest[w] = v;
        }
    }
    std::sort(furthest.begin(), furthest.end());
    furthest.erase(std::unique(furthest.begin(), furthest.end()), furthest.end());
    std::vector<Vec3> points;
    if (!count) return points;
    for (size_t v : furthest) points.push_back({mesh.vertices[v * 6], mesh.vertices[v * 6 + 1], mesh.vertices[v * 6 + 2]});
    return points;
}
