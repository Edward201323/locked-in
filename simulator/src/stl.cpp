#include "stl.h"

#include "normalstore.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>

#include <strings.h>

namespace {

const size_t kBinaryHeaderBytes = kBytesBeforeBinaryTriangles;
const size_t kBinaryCountOffset = 80;
const size_t kBinaryTriangleBytes = 50;

Vec3 facetNormal(const Vec3 corners[3], const Vec3& fileNormal) {
    const Vec3 normal = cross(corners[1] - corners[0], corners[2] - corners[0]);
    return length(normal) > 0 ? normalize(normal) : normalize(fileNormal);
}

void widenBounds(Vec3& low, Vec3& high, const Vec3 corners[3]) {
    for (int i = 0; i < 3; ++i) {
        low = minPerAxis(low, corners[i]);
        high = maxPerAxis(high, corners[i]);
    }
}

void writePositions(Mesh& mesh, size_t triangle, const Vec3 corners[3]) {
    float* const floats = &mesh.vertices[triangle * kFloatsPerTriangle];
    for (int i = 0; i < 3; ++i) {
        float* const vertex = floats + i * kFloatsPerVertex;
        vertex[0] = static_cast<float>(corners[i].x);
        vertex[1] = static_cast<float>(corners[i].y);
        vertex[2] = static_cast<float>(corners[i].z);
    }
}

void writeNormal(Mesh& mesh, size_t triangle, const Vec3& normal) {
    float* const floats = &mesh.vertices[triangle * kFloatsPerTriangle];
    for (int i = 0; i < 3; ++i) {
        float* const vertexNormal = floats + i * kFloatsPerVertex + kFloatsBeforeNormal;
        vertexNormal[0] = static_cast<float>(normal.x);
        vertexNormal[1] = static_cast<float>(normal.y);
        vertexNormal[2] = static_cast<float>(normal.z);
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

bool beginsAsAscii(const std::string& data) {
    return strncasecmp(data.c_str(), "solid", 5) == 0;
}

bool isBinary(const std::string& data) {
    const std::optional<BinaryStl> binary = binaryStlWith(data, data.size());
    return binary && data.size() == binary->bytesPromised;
}

void parseBinary(const std::string& data, Mesh& mesh, const StoredNormals& stored) {
    const uint32_t count = binaryTriangleCount(data);
    if (count == 0) return;
    mesh.vertices.resize(count * kFloatsPerTriangle);
    Vec3 low = readVec3(data.data() + kBinaryHeaderBytes + 12);
    Vec3 high = low;
    for (uint32_t i = 0; i < count; ++i) {
        const char* record = data.data() + kBinaryHeaderBytes + i * kBinaryTriangleBytes;
        const Vec3 corners[3] = {readVec3(record + 12), readVec3(record + 24), readVec3(record + 36)};
        widenBounds(low, high, corners);
        writePositions(mesh, i, corners);
        if (stored.wereFound()) {
            stored.copyToTriangle(i, &mesh.vertices[i * kFloatsPerTriangle]);
        } else {
            writeNormal(mesh, i, facetNormal(corners, readVec3(record)));
        }
    }
    mesh.low = low;
    mesh.high = high;
}

class Words {
public:
    explicit Words(const std::string& text) : at_(text.c_str()), end_(text.c_str() + text.size()) {}

    bool next() {
        while (at_ < end_ && isBlank(*at_)) ++at_;
        begin_ = at_;
        while (at_ < end_ && !isBlank(*at_)) ++at_;
        return begin_ < at_;
    }

    bool is(const char* word) const {
        const size_t length = static_cast<size_t>(at_ - begin_);
        return std::strlen(word) == length && strncasecmp(begin_, word, length) == 0;
    }

    bool nextNumbers(Vec3& numbers) {
        for (double* const number : {&numbers.x, &numbers.y, &numbers.z}) {
            if (!next()) return false;
            char* numberEnd = nullptr;
            *number = std::strtod(begin_, &numberEnd);
            if (numberEnd != at_) return false;
        }
        return true;
    }

private:
    static bool isBlank(char c) { return c == ' ' || (c >= '\t' && c <= '\r'); }

    const char* begin_ = nullptr;
    const char* at_;
    const char* const end_;
};

bool parseAscii(const std::string& data, Mesh& mesh) {
    if (!beginsAsAscii(data)) return false;
    Words words(data);
    Vec3 fileNormal, corners[3];
    int corner = 0;
    while (words.next()) {
        if (words.is("normal")) {
            if (!words.nextNumbers(fileNormal)) return false;
        } else if (words.is("vertex")) {
            if (!words.nextNumbers(corners[corner])) return false;
            if (++corner == 3) {
                const size_t triangle = mesh.triangleCount();
                mesh.vertices.resize(mesh.vertices.size() + kFloatsPerTriangle);
                if (triangle == 0) {
                    mesh.low = corners[0];
                    mesh.high = corners[0];
                }
                widenBounds(mesh.low, mesh.high, corners);
                writePositions(mesh, triangle, corners);
                writeNormal(mesh, triangle, facetNormal(corners, fileNormal));
                corner = 0;
            }
        }
    }
    return corner == 0;
}

bool allCornersAreNumbers(const Mesh& mesh) {
    for (size_t v = 0; v < mesh.vertices.size(); v += kFloatsPerVertex) {
        const float* const at = &mesh.vertices[v];
        if (!std::isfinite(at[0]) || !std::isfinite(at[1]) || !std::isfinite(at[2])) return false;
    }
    return true;
}

void copyToAllTriangles(const StoredNormals& stored, Mesh& mesh) {
    for (size_t i = 0; i < mesh.triangleCount(); ++i) {
        stored.copyToTriangle(i, &mesh.vertices[i * kFloatsPerTriangle]);
    }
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
    const float* const vertex = &mesh.vertices[index * kFloatsPerVertex];
    return {vertex[0], vertex[1], vertex[2]};
}

std::vector<Vec3> evenlySpreadDirections(int count) {
    std::vector<Vec3> directions;
    for (int i = 0; i < count; ++i) {
        const double z = 1 - 2 * (i + 0.5) / count;
        const double radius = std::sqrt(1 - z * z);
        const double azimuth = i * M_PI * (3 - std::sqrt(5.0));
        directions.push_back({radius * std::cos(azimuth), radius * std::sin(azimuth), z});
    }
    return directions;
}

bool parse(const std::string& data, Mesh& mesh, const NormalStore* store, bool& usedStore, std::string& trouble) {
    mesh = Mesh();
    mesh.fingerprint = fingerprint(data.data(), data.size());
    StoredNormals stored;
    if (isBinary(data)) {
        if (store) stored = store->find(mesh.fingerprint, binaryTriangleCount(data));
        parseBinary(data, mesh, stored);
    } else if (parseAscii(data, mesh)) {
        if (store) stored = store->find(mesh.fingerprint, mesh.triangleCount());
        if (stored.wereFound()) copyToAllTriangles(stored, mesh);
    } else {
        trouble = "is not a valid STL file";
        return false;
    }
    usedStore = stored.wereFound();
    if (mesh.vertices.empty()) {
        trouble = "has no triangles";
        return false;
    }
    if (!allCornersAreNumbers(mesh)) {
        trouble = "is damaged: some of its corners are not numbers";
        return false;
    }
    return true;
}

bool load(const std::string& path, Mesh& mesh, const NormalStore* store, bool& usedStore, std::string& error) {
    std::string data;
    if (!readWholeFile(path, data)) {
        error = "cannot open " + path;
        return false;
    }
    std::string trouble;
    if (parse(data, mesh, store, usedStore, trouble)) return true;
    error = path + " " + trouble;
    return false;
}

}

bool loadStl(const std::string& path, Mesh& mesh, std::string& error) {
    bool usedStore = false;
    return load(path, mesh, nullptr, usedStore, error);
}

bool loadStl(const std::string& path, Mesh& mesh, const NormalStore& store, bool& usedStore, std::string& error) {
    return load(path, mesh, &store, usedStore, error);
}

bool parseStl(const std::string& data, Mesh& mesh, std::string& trouble) {
    bool usedStore = false;
    return parse(data, mesh, nullptr, usedStore, trouble);
}

std::optional<BinaryStl> binaryStlWith(const std::string& beginning, size_t fileSize) {
    if (beginning.size() < kBinaryHeaderBytes || fileSize < kBinaryHeaderBytes) return std::nullopt;
    const size_t promised = binaryTriangleCount(beginning);
    const size_t present = (fileSize - kBinaryHeaderBytes) / kBinaryTriangleBytes;
    const size_t bytesPromised = kBinaryHeaderBytes + promised * kBinaryTriangleBytes;
    if (beginsAsAscii(beginning) && fileSize != bytesPromised) return std::nullopt;
    return BinaryStl{promised, present, bytesPromised};
}

std::string binaryStlOf(const Mesh& mesh, const std::string& madeBy) {
    const uint32_t count = static_cast<uint32_t>(mesh.triangleCount());
    std::string data(kBinaryHeaderBytes + count * kBinaryTriangleBytes, '\0');
    data.replace(0, std::min(madeBy.size(), kBinaryCountOffset), madeBy, 0, kBinaryCountOffset);
    std::memcpy(&data[kBinaryCountOffset], &count, sizeof count);
    for (uint32_t i = 0; i < count; ++i) {
        const float* const floats = &mesh.vertices[i * kFloatsPerTriangle];
        char* const record = &data[kBinaryHeaderBytes + i * kBinaryTriangleBytes];
        const size_t kPointBytes = 3 * sizeof(float);
        std::memcpy(record, floats + kFloatsBeforeNormal, kPointBytes);
        for (int corner = 0; corner < 3; ++corner) {
            std::memcpy(record + (corner + 1) * kPointBytes, floats + corner * kFloatsPerVertex, kPointBytes);
        }
    }
    return data;
}

void setFacetNormalsAndBounds(Mesh& mesh) {
    if (mesh.vertices.empty()) return;
    mesh.low = vertexPosition(mesh, 0);
    mesh.high = mesh.low;
    for (size_t i = 0; i < mesh.triangleCount(); ++i) {
        const Vec3 corners[3] = {vertexPosition(mesh, 3 * i), vertexPosition(mesh, 3 * i + 1),
                                 vertexPosition(mesh, 3 * i + 2)};
        widenBounds(mesh.low, mesh.high, corners);
        writeNormal(mesh, i, facetNormal(corners, {0, 0, 1}));
    }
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

std::vector<Vec3> outermostPoints(const Mesh& mesh, int directionCount) {
    const size_t vertexCount = mesh.vertices.size() / kFloatsPerVertex;
    if (vertexCount == 0) return {};

    const std::vector<Vec3> ways = evenlySpreadDirections(directionCount);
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
