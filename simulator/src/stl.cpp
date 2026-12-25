#include "stl.h"

#include <algorithm>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <sstream>

namespace {

const size_t kBinaryHeaderBytes = 84;
const size_t kBinaryCountOffset = 80;
const size_t kBinaryTriangleBytes = 50;

Vec3 facetNormal(const Vec3 corners[3], const Vec3& fileNormal) {
    const Vec3 normal = cross(corners[1] - corners[0], corners[2] - corners[0]);
    return length(normal) > 0 ? normalize(normal) : normalize(fileNormal);
}

void addTriangle(Mesh& mesh, const Vec3 corners[3], const Vec3& fileNormal) {
    if (mesh.vertices.empty()) {
        mesh.low = corners[0];
        mesh.high = corners[0];
    }
    const Vec3 normal = facetNormal(corners, fileNormal);
    const size_t start = mesh.vertices.size();
    mesh.vertices.resize(start + 18);
    for (int i = 0; i < 3; ++i) {
        const Vec3& p = corners[i];
        mesh.low = minPerAxis(mesh.low, p);
        mesh.high = maxPerAxis(mesh.high, p);
        const double vertex[6] = {p.x, p.y, p.z, normal.x, normal.y, normal.z};
        for (int k = 0; k < 6; ++k) mesh.vertices[start + i * 6 + k] = static_cast<float>(vertex[k]);
    }
}

Vec3 readVec3(const char* bytes) {
    float values[3];
    std::memcpy(values, bytes, sizeof values);
    return {values[0], values[1], values[2]};
}

uint32_t binaryTriangleCount(const std::string& data) {
    uint32_t count = 0;
    if (data.size() >= kBinaryHeaderBytes) std::memcpy(&count, data.data() + kBinaryCountOffset, sizeof count);
    return count;
}

bool isBinary(const std::string& data) {
    return data.size() >= kBinaryHeaderBytes &&
           data.size() == kBinaryHeaderBytes + binaryTriangleCount(data) * kBinaryTriangleBytes;
}

void parseBinary(const std::string& data, Mesh& mesh) {
    const uint32_t count = binaryTriangleCount(data);
    mesh.vertices.reserve(static_cast<size_t>(count) * 18);
    for (uint32_t i = 0; i < count; ++i) {
        const char* record = data.data() + kBinaryHeaderBytes + i * kBinaryTriangleBytes;
        const Vec3 fileNormal = readVec3(record);
        const Vec3 corners[3] = {readVec3(record + 12), readVec3(record + 24), readVec3(record + 36)};
        addTriangle(mesh, corners, fileNormal);
    }
}

bool parseAscii(const std::string& data, Mesh& mesh) {
    if (data.compare(0, 5, "solid") != 0) return false;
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

bool readWholeFile(const std::string& path, std::string& data) {
    std::ifstream file(path, std::ios::binary);
    if (!file) return false;
    std::error_code failed;
    const uintmax_t size = std::filesystem::file_size(path, failed);
    data.assign(failed ? 0 : static_cast<size_t>(size), '\0');
    file.read(&data[0], static_cast<std::streamsize>(data.size()));
    data.resize(static_cast<size_t>(file.gcount()));
    return true;
}

uint64_t rotateLeft(uint64_t x, int bits) {
    return x << bits | x >> (64 - bits);
}

Vec3 vertexPosition(const Mesh& mesh, size_t index) {
    return {mesh.vertices[index * 6], mesh.vertices[index * 6 + 1], mesh.vertices[index * 6 + 2]};
}

std::vector<Vec3> evenlySpreadDirections(int count) {
    std::vector<Vec3> directions;
    for (int i = 0; i < count; ++i) {
        const double z = 1 - 2 * (i + 0.5) / count;
        const double radius = std::sqrt(1 - z * z);
        const double goldenAngleTurns = i * M_PI * (3 - std::sqrt(5.0));
        directions.push_back({radius * std::cos(goldenAngleTurns), radius * std::sin(goldenAngleTurns), z});
    }
    return directions;
}

}

bool loadStl(const std::string& path, Mesh& mesh, std::string& error) {
    std::string data;
    if (!readWholeFile(path, data)) {
        error = "cannot open " + path;
        return false;
    }
    mesh = Mesh();
    mesh.fingerprint = fingerprint(data.data(), data.size());
    if (isBinary(data)) {
        parseBinary(data, mesh);
    } else if (!parseAscii(data, mesh)) {
        error = path + " is not a valid STL file";
        return false;
    }
    if (mesh.vertices.empty()) {
        error = path + " has no triangles";
        return false;
    }
    return true;
}

uint64_t fingerprint(const char* data, size_t size) {
    const uint64_t kOdd = 0x9e3779b97f4a7c15ull;
    uint64_t lanes[8] = {1, 2, 3, 4, 5, 6, 7, 8};
    uint64_t words[8];
    auto mixWordsIntoLanes = [&] {
        for (int i = 0; i < 8; ++i) lanes[i] = (rotateLeft(lanes[i], 29) ^ words[i]) * kOdd;
    };
    size_t at = 0;
    for (; at + sizeof words <= size; at += sizeof words) {
        std::memcpy(words, data + at, sizeof words);
        mixWordsIntoLanes();
    }
    std::memset(words, 0, sizeof words);
    if (size > at) std::memcpy(words, data + at, size - at);
    mixWordsIntoLanes();

    uint64_t sum = size;
    for (uint64_t lane : lanes) sum = (rotateLeft(sum, 23) ^ lane ^ lane >> 32) * kOdd;
    return sum ^ sum >> 29;
}

std::vector<Vec3> outermostPoints(const Mesh& mesh, int directions) {
    const size_t vertexCount = mesh.vertices.size() / 6;
    if (vertexCount == 0) return {};

    const std::vector<Vec3> ways = evenlySpreadDirections(directions);
    std::vector<size_t> furthestVertex(ways.size(), 0);
    std::vector<double> furthestDistance(ways.size(), -1e300);
    for (size_t v = 0; v < vertexCount; ++v) {
        const Vec3 p = vertexPosition(mesh, v);
        for (size_t w = 0; w < ways.size(); ++w) {
            const double distance = dot(p, ways[w]);
            if (distance > furthestDistance[w]) {
                furthestDistance[w] = distance;
                furthestVertex[w] = v;
            }
        }
    }
    std::sort(furthestVertex.begin(), furthestVertex.end());
    furthestVertex.erase(std::unique(furthestVertex.begin(), furthestVertex.end()), furthestVertex.end());

    std::vector<Vec3> points;
    for (size_t v : furthestVertex) points.push_back(vertexPosition(mesh, v));
    return points;
}
