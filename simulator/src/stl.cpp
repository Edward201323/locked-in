#include "stl.h"

#include <algorithm>
#include <cstdint>
#include <cstring>
#include <fstream>
#include <iterator>
#include <sstream>

namespace {

void addTriangle(Mesh& mesh, const Vec3 corners[3], Vec3 fileNormal) {
    Vec3 normal = cross(corners[1] - corners[0], corners[2] - corners[0]);
    normal = length(normal) > 0 ? normalize(normal) : normalize(fileNormal);
    for (int i = 0; i < 3; ++i) {
        const Vec3& p = corners[i];
        if (mesh.vertices.empty()) mesh.low = mesh.high = p;
        mesh.low = {std::min(mesh.low.x, p.x), std::min(mesh.low.y, p.y), std::min(mesh.low.z, p.z)};
        mesh.high = {std::max(mesh.high.x, p.x), std::max(mesh.high.y, p.y), std::max(mesh.high.z, p.z)};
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

void parseBinary(const std::string& data, uint32_t count, Mesh& mesh) {
    mesh.vertices.reserve(static_cast<size_t>(count) * 18);
    for (uint32_t i = 0; i < count; ++i) {
        const char* record = data.data() + kHeaderBytes + i * kTriangleBytes;
        Vec3 corners[3] = {readVec3(record + 12), readVec3(record + 24), readVec3(record + 36)};
        addTriangle(mesh, corners, readVec3(record));
    }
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

bool loadStl(const std::string& path, Mesh& mesh, std::string& error) {
    std::ifstream file(path, std::ios::binary);
    if (!file) {
        error = "cannot open " + path;
        return false;
    }
    std::string data((std::istreambuf_iterator<char>(file)), std::istreambuf_iterator<char>());
    mesh = Mesh();

    uint32_t count = 0;
    if (data.size() >= kHeaderBytes) std::memcpy(&count, data.data() + 80, sizeof count);
    if (data.size() >= kHeaderBytes && data.size() == kHeaderBytes + count * kTriangleBytes) {
        parseBinary(data, count, mesh);
    } else if (data.compare(0, 5, "solid") != 0 || !parseAscii(data, mesh)) {
        error = path + " is not a valid STL file";
        return false;
    }
    if (mesh.vertices.empty()) {
        error = path + " has no triangles";
        return false;
    }
    return true;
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
