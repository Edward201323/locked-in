#include "part_file.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <optional>
#include <system_error>

#include "normals.h"
#include "normalstore.h"
#include "scene_layout.h"

namespace {
const size_t kMostBytesEvenAsText = 400000000;
const double kFarthestCorner = 1e6;

std::string withThousandsApart(size_t number) {
    std::string digits = std::to_string(number);
    for (int at = static_cast<int>(digits.size()) - 3; at > 0; at -= 3) digits.insert(at, ",");
    return digits;
}

std::string tooManyTriangles(size_t triangles) {
    return "is too big: it has " + withThousandsApart(triangles) + " triangles, and a part can have " +
           withThousandsApart(kMostTrianglesInPart) + " at most. Make it simpler in a 3D program first.";
}

std::string troubleBeforeReading(const std::filesystem::path& path, size_t& size) {
    std::error_code failed;
    const std::filesystem::file_status status = std::filesystem::status(path, failed);
    if (!std::filesystem::exists(status)) return "is not there any more.";
    if (!std::filesystem::is_regular_file(status)) return "is not a file.";
    size = static_cast<size_t>(std::filesystem::file_size(path, failed));
    if (failed) return "cannot be read.";
    if (size == 0) return "is empty.";
    return "";
}

std::string troubleOfSize(const std::string& beginning, size_t size) {
    const size_t kMorePromisedThanAnyFileHas = 100000000;
    if (const std::optional<BinaryStl> binary = binaryStlWith(beginning, size)) {
        const size_t promised = binary->trianglesPromised;
        const size_t present = binary->trianglesPresent;
        const bool isNoStl = promised > kMorePromisedThanAnyFileHas || (present == 0 && promised > 0);
        if (isNoStl) return "is not an STL file, or it is damaged.";
        if (promised > kMostTrianglesInPart) return tooManyTriangles(promised);
        if (present < promised) {
            return "is cut short: it should have " + withThousandsApart(promised) + " triangles, but only " +
                   withThousandsApart(present) + " are there.";
        }
    }
    if (size > kMostBytesEvenAsText) {
        return "is too big: it has " + withThousandsApart(size / 1000000) + " MB, and " +
               withThousandsApart(kMostBytesEvenAsText / 1000000) + " MB is the most. Make it simpler in a 3D program first.";
    }
    return "";
}

void cutOffNotesAfterTriangles(std::string& data) {
    const std::optional<BinaryStl> binary = binaryStlWith(data, data.size());
    if (binary && data.size() > binary->bytesPromised) data.resize(binary->bytesPromised);
}

std::string readTrouble(const std::filesystem::path& path, std::string& data) {
    size_t size = 0;
    const std::string trouble = troubleBeforeReading(path, size);
    if (!trouble.empty()) return trouble;
    std::ifstream file(path, std::ios::binary);
    data.assign(std::min(size, kBytesBeforeBinaryTriangles), '\0');
    if (!file.read(&data[0], static_cast<std::streamsize>(data.size()))) return "cannot be read.";
    const std::string troubleWithSize = troubleOfSize(data, size);
    if (!troubleWithSize.empty()) return troubleWithSize;
    const size_t alreadyRead = data.size();
    data.resize(size);
    file.read(&data[alreadyRead], static_cast<std::streamsize>(size - alreadyRead));
    data.resize(alreadyRead + static_cast<size_t>(file.gcount()));
    cutOffNotesAfterTriangles(data);
    return "";
}

std::string lowercase(std::string text) {
    std::transform(text.begin(), text.end(), text.begin(), [](unsigned char c) { return std::tolower(c); });
    return text;
}

bool isTextWithoutItsEnd(const std::string& data) {
    const size_t kLongestLastLine = 1000;
    const std::string kBegin = "solid";
    const std::string kEnd = "endsolid";
    const bool isText = lowercase(data.substr(0, kBegin.size())) == kBegin && !binaryStlWith(data, data.size());
    const std::string tail = lowercase(data.substr(data.size() - std::min(data.size(), kLongestLastLine)));
    return isText && tail.find(kEnd) == std::string::npos;
}

double longestSideOf(const Mesh& mesh) {
    const Vec3 size = mesh.high - mesh.low;
    return std::max({size.x, size.y, size.z});
}

struct Unit {
    double metres;
    std::string remark;
};

Unit unitFor(double longestSide) {
    const double kMillimetre = 0.001;
    const bool wouldBeSpeckInMillimetres = longestSide < 1;
    const double metres = longestSide * (wouldBeSpeckInMillimetres ? 1 : kMillimetre);
    const auto resized = [&](double newMetres) {
        char remark[120];
        const char* const format = metres > kPartSideMetres.high
                                       ? "It was %.0f cm long, so it was made %.0f cm. You can change its size."
                                       : "It was %.3g cm long, so it was made %.0f cm. You can change its size.";
        std::snprintf(remark, sizeof remark, format, metres * 100, newMetres * 100);
        return Unit{newMetres / longestSide, remark};
    };
    const double kSmallestMetres = 0.001;
    if (metres > kPartSideMetres.high) return resized(0.2);
    if (metres < kSmallestMetres) return resized(0.05);
    return {metres / longestSide, ""};
}

void putInMiddle(Mesh& mesh, double metresPerUnit) {
    const Vec3 middle = (mesh.low + mesh.high) * 0.5;
    for (size_t v = 0; v < mesh.vertices.size(); v += kFloatsPerVertex) {
        float* const at = &mesh.vertices[v];
        at[0] = static_cast<float>((at[0] - middle.x) * metresPerUnit);
        at[1] = static_cast<float>((at[1] - middle.y) * metresPerUnit);
        at[2] = static_cast<float>((at[2] - middle.z) * metresPerUnit);
    }
}

std::string troubleWithShape(const Mesh& mesh) {
    if (mesh.triangleCount() > kMostTrianglesInPart) return tooManyTriangles(mesh.triangleCount());
    const Vec3 farthest = maxPerAxis(mesh.high, mesh.low * -1);
    if (std::max({farthest.x, farthest.y, farthest.z}) > kFarthestCorner) {
        return "is damaged: some of its corners are impossibly far away.";
    }
    if (longestSideOf(mesh) <= 0) return "has no size: all its corners are in one place.";
    return "";
}

std::string readShape(const std::filesystem::path& path, Mesh& mesh) {
    std::string data;
    const std::string trouble = readTrouble(path, data);
    if (!trouble.empty()) return trouble;
    if (isTextWithoutItsEnd(data)) return "is cut short: its end is missing.";
    std::string troubleParsing;
    if (!parseStl(data, mesh, troubleParsing)) return troubleParsing + ".";
    return troubleWithShape(mesh);
}

void addTo(Mesh& all, Mesh mesh) {
    if (all.vertices.empty()) {
        all = std::move(mesh);
        return;
    }
    all.vertices.insert(all.vertices.end(), mesh.vertices.begin(), mesh.vertices.end());
    all.low = minPerAxis(all.low, mesh.low);
    all.high = maxPerAxis(all.high, mesh.high);
}

}

bool readPartFiles(const std::vector<std::filesystem::path>& paths, StlUnits units, const std::atomic<bool>& cancelled,
                   PartFile& file, std::string& error) {
    const std::string kNotNeeded = "It was not needed any more.";
    Mesh all;
    for (const std::filesystem::path& path : paths) {
        Mesh mesh;
        const std::string trouble = readShape(path, mesh);
        if (!trouble.empty()) {
            error = path.filename().string() + " " + trouble;
            return false;
        }
        if (all.triangleCount() + mesh.triangleCount() > kMostTrianglesInPart) {
            error = "These files are too big together: a part can have " + withThousandsApart(kMostTrianglesInPart) +
                    " triangles at most. Add them as separate parts.";
            return false;
        }
        addTo(all, std::move(mesh));
        if (cancelled) {
            error = kNotNeeded;
            return false;
        }
    }

    std::string remark;
    if (units == StlUnits::Unknown) {
        const Unit unit = unitFor(longestSideOf(all));
        remark = unit.remark;
        putInMiddle(all, unit.metres);
    }
    setFacetNormalsAndBounds(all);
    smoothNormals(all, kCreaseDegrees);
    if (cancelled) {
        error = kNotNeeded;
        return false;
    }
    const std::shared_ptr<const ReadyMesh> ready = makeReady(std::move(all));
    if (ready->shape->triangleCount() == 0 || ready->solid->isEmpty()) {
        error = paths[0].filename().string() + " has no surface: all its triangles are thin as a line.";
        return false;
    }
    if (!ready->body.get().isInsideKnown) remark += (remark.empty() ? "" : " ") + std::string(kInsideUnknownWords);
    file = {ready, remark};
    return true;
}
