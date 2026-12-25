#include "normalstore.h"

#include <algorithm>
#include <array>
#include <atomic>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <thread>
#include <unordered_map>
#include <vector>

#include <fcntl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>

#include "normals.h"

namespace {

struct FileHeader {
    char magic[8];
    uint64_t fingerprintOfHeaderAndParts;
    uint64_t codeVersion;
    double creaseDegrees;
    uint64_t partCount;
};

struct PartEntry {
    uint64_t stlFingerprint;
    uint64_t dataFingerprint;
    uint64_t dataOffset;
    uint64_t dataBytes;
    uint64_t cornerCount;
    uint64_t normalCount;
};

const char kMagic[8] = {'S', 'O', '1', '0', '1', 'n', 'r', 'm'};
const size_t kFingerprintedFrom = offsetof(FileHeader, codeVersion);
const size_t kNormalBytes = 3 * sizeof(float);
const size_t kDataAlignment = 8;

using NormalBits = std::array<uint32_t, 3>;

struct NormalBitsHash {
    size_t operator()(const NormalBits& normal) const {
        return fingerprint(reinterpret_cast<const char*>(normal.data()), kNormalBytes);
    }
};

size_t bytesPerIndex(size_t normalCount) {
    return normalCount <= 65536 ? sizeof(uint16_t) : sizeof(uint32_t);
}

uint64_t currentCodeVersion() {
    const std::string hashOfSources = NORMALS_CODE;
    return fingerprint(hashOfSources.data(), hashOfSources.size());
}

size_t partCountIfUsable(const char* data, size_t size) {
    FileHeader header;
    std::memcpy(&header, data, sizeof header);
    if (std::memcmp(header.magic, kMagic, sizeof kMagic) != 0) return 0;
    if (header.codeVersion != currentCodeVersion() || header.creaseDegrees != kCreaseDegrees) return 0;
    if (header.partCount > (size - sizeof header) / sizeof(PartEntry)) return 0;
    const size_t fingerprintedBytes = sizeof header - kFingerprintedFrom + header.partCount * sizeof(PartEntry);
    if (fingerprint(data + kFingerprintedFrom, fingerprintedBytes) != header.fingerprintOfHeaderAndParts) {
        return 0;
    }
    return header.partCount;
}

bool isIntact(const PartEntry& part, const char* data, size_t size) {
    if (part.dataOffset > size || part.dataBytes > size - part.dataOffset) return false;
    if (part.dataOffset % kDataAlignment != 0 || part.normalCount > part.cornerCount) return false;
    const size_t expectedBytes =
        part.normalCount * kNormalBytes + part.cornerCount * bytesPerIndex(part.normalCount);
    if (part.dataBytes != expectedBytes) return false;
    return fingerprint(data + part.dataOffset, part.dataBytes) == part.dataFingerprint;
}

template <typename Index>
void appendIndices(std::string& bytes, const std::vector<uint32_t>& indices) {
    for (uint32_t index : indices) {
        const Index stored = static_cast<Index>(index);
        bytes.append(reinterpret_cast<const char*>(&stored), sizeof stored);
    }
}

struct PackedNormals {
    std::string bytes;
    size_t cornerCount = 0;
    size_t normalCount = 0;
};

PackedNormals packNormals(const Mesh& mesh) {
    std::unordered_map<NormalBits, uint32_t, NormalBitsHash> indexOf;
    std::vector<uint32_t> cornerIndices;
    PackedNormals packed;
    for (size_t vertex = 0; vertex < mesh.vertices.size(); vertex += kFloatsPerVertex) {
        NormalBits normal;
        std::memcpy(normal.data(), &mesh.vertices[vertex + kFloatsBeforeNormal], kNormalBytes);
        const auto [found, isNew] = indexOf.insert({normal, static_cast<uint32_t>(indexOf.size())});
        if (isNew) packed.bytes.append(reinterpret_cast<const char*>(normal.data()), kNormalBytes);
        cornerIndices.push_back(found->second);
    }
    packed.cornerCount = cornerIndices.size();
    packed.normalCount = indexOf.size();
    if (bytesPerIndex(packed.normalCount) == sizeof(uint16_t)) {
        appendIndices<uint16_t>(packed.bytes, cornerIndices);
    } else {
        appendIndices<uint32_t>(packed.bytes, cornerIndices);
    }
    return packed;
}

bool replaceFileAtomically(const std::string& path, const std::string& bytes) {
    const std::string unfinished = path + "." + std::to_string(getpid()) + ".new";
    std::ofstream file(unfinished, std::ios::binary);
    file.write(bytes.data(), static_cast<std::streamsize>(bytes.size()));
    file.close();
    if (!file) return false;
    std::error_code failed;
    std::filesystem::rename(unfinished, path, failed);
    return !failed;
}

}

NormalStore::NormalStore(const std::string& path) {
    const int file = open(path.c_str(), O_RDONLY);
    if (file < 0) return;
    struct stat about;
    if (fstat(file, &about) == 0 && S_ISREG(about.st_mode) &&
        about.st_size >= static_cast<off_t>(sizeof(FileHeader))) {
        void* const mapped = mmap(nullptr, static_cast<size_t>(about.st_size), PROT_READ, MAP_PRIVATE, file, 0);
        if (mapped != MAP_FAILED) {
            data_ = static_cast<const char*>(mapped);
            size_ = static_cast<size_t>(about.st_size);
        }
    }
    close(file);
    if (data_) partCount_ = partCountIfUsable(data_, size_);
}

NormalStore::~NormalStore() {
    if (data_) munmap(const_cast<char*>(data_), size_);
}

StoredNormals NormalStore::find(uint64_t stlFingerprint, size_t triangleCount) const {
    for (size_t i = 0; i < partCount_; ++i) {
        PartEntry part;
        std::memcpy(&part, data_ + sizeof(FileHeader) + i * sizeof part, sizeof part);
        if (part.stlFingerprint != stlFingerprint || part.cornerCount != triangleCount * 3) continue;
        if (!isIntact(part, data_, size_)) return {};
        const char* const normals = data_ + part.dataOffset;
        const char* const indices = normals + part.normalCount * kNormalBytes;
        StoredNormals found;
        found.normals = reinterpret_cast<const float*>(normals);
        if (bytesPerIndex(part.normalCount) == sizeof(uint16_t)) {
            found.shortIndices = reinterpret_cast<const uint16_t*>(indices);
        } else {
            found.longIndices = reinterpret_cast<const uint32_t*>(indices);
        }
        return found;
    }
    return {};
}

bool NormalStore::write(const std::string& path, const std::map<std::string, Mesh>& meshes, std::string& error) {
    const size_t dataStart = sizeof(FileHeader) + meshes.size() * sizeof(PartEntry);
    std::vector<PartEntry> parts;
    std::string allData;
    for (const auto& [name, mesh] : meshes) {
        const PackedNormals packed = packNormals(mesh);
        PartEntry part;
        part.stlFingerprint = mesh.fingerprint;
        part.dataFingerprint = fingerprint(packed.bytes.data(), packed.bytes.size());
        part.dataOffset = dataStart + allData.size();
        part.dataBytes = packed.bytes.size();
        part.cornerCount = packed.cornerCount;
        part.normalCount = packed.normalCount;
        parts.push_back(part);
        allData += packed.bytes;
        allData.resize((allData.size() + kDataAlignment - 1) / kDataAlignment * kDataAlignment);
    }

    FileHeader header = {{}, 0, currentCodeVersion(), kCreaseDegrees, parts.size()};
    std::memcpy(header.magic, kMagic, sizeof kMagic);
    std::string bytes(reinterpret_cast<const char*>(&header), sizeof header);
    bytes.append(reinterpret_cast<const char*>(parts.data()), parts.size() * sizeof(PartEntry));
    header.fingerprintOfHeaderAndParts =
        fingerprint(bytes.data() + kFingerprintedFrom, bytes.size() - kFingerprintedFrom);
    std::memcpy(&bytes[0], &header, sizeof header);
    bytes += allData;

    if (!replaceFileAtomically(path, bytes)) {
        error = "cannot write " + path;
        return false;
    }
    return true;
}

bool loadParts(std::map<std::string, Mesh>& meshes, const NormalStore& store, int& partsNotInStore,
               std::string& error) {
    struct Job {
        const std::string* path;
        Mesh* mesh;
        uintmax_t fileBytes;
        std::string error;
    };
    std::vector<Job> jobs;
    for (auto& [path, mesh] : meshes) {
        std::error_code failed;
        const uintmax_t fileBytes = std::filesystem::file_size(path, failed);
        jobs.push_back({&path, &mesh, failed ? 0 : fileBytes, ""});
    }
    std::vector<Job*> largestFirst;
    for (Job& job : jobs) largestFirst.push_back(&job);
    std::stable_sort(largestFirst.begin(), largestFirst.end(),
                     [](const Job* a, const Job* b) { return a->fileBytes > b->fileBytes; });

    std::atomic<size_t> nextJob{0};
    std::atomic<int> smoothedHere{0};
    auto work = [&] {
        while (true) {
            const size_t i = nextJob++;
            if (i >= largestFirst.size()) return;
            Job& job = *largestFirst[i];
            bool usedStore = false;
            const bool isLoaded = loadStl(*job.path, *job.mesh, store, usedStore, job.error);
            if (!isLoaded || usedStore) continue;
            smoothNormals(*job.mesh, kCreaseDegrees);
            ++smoothedHere;
        }
    };
    const size_t kMostThreadsThatHelp = 4;
    const size_t threadCount = std::min(jobs.size(), kMostThreadsThatHelp);
    std::vector<std::thread> workers;
    for (size_t i = 1; i < threadCount; ++i) workers.emplace_back(work);
    work();
    for (std::thread& worker : workers) worker.join();

    partsNotInStore = smoothedHere;
    for (const Job& job : jobs) {
        if (job.error.empty()) continue;
        error = job.error;
        return false;
    }
    return true;
}
