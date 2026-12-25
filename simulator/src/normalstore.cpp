#include "normalstore.h"

#include <algorithm>
#include <array>
#include <atomic>
#include <cstdio>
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

namespace {

struct Header {
    char magic[8];
    uint64_t check;    // the fingerprint of what follows, up to the end of the list of parts
    uint64_t code;     // the version of smoothNormals
    double crease;
    uint64_t parts;
};
struct Part {
    uint64_t file, check;      // the fingerprints of the STL file and of this part's normals below
    uint64_t begin, size;      // where those are: first the different normals, then which of them each corner has
    uint64_t corners, normals;
};
const char kMagic[8] = {'S', 'O', '1', '0', '1', 'n', 'r', 'm'};
const size_t kChecked = offsetof(Header, code);

size_t indexBytes(size_t normals) { return normals <= 65536 ? 2 : 4; }

uint64_t thisCode() {
    const std::string code = NORMALS_CODE;
    return fingerprint(code.data(), code.size());
}

}

NormalStore::NormalStore(const std::string& path) {
    const int file = open(path.c_str(), O_RDONLY);
    if (file < 0) return;
    struct stat about;
    if (fstat(file, &about) == 0 && S_ISREG(about.st_mode) && about.st_size >= static_cast<off_t>(sizeof(Header))) {
        void* const mapped = mmap(nullptr, static_cast<size_t>(about.st_size), PROT_READ, MAP_PRIVATE, file, 0);
        if (mapped != MAP_FAILED) data_ = static_cast<const char*>(mapped), size_ = static_cast<size_t>(about.st_size);
    }
    close(file);
    if (!data_) return;
    Header header;
    std::memcpy(&header, data_, sizeof header);
    if (std::memcmp(header.magic, kMagic, sizeof kMagic) != 0 || header.code != thisCode() || header.crease != kCreaseDegrees) return;
    if (header.parts > (size_ - sizeof header) / sizeof(Part)) return;
    if (fingerprint(data_ + kChecked, sizeof header - kChecked + header.parts * sizeof(Part)) != header.check) return;
    parts_ = header.parts;
}

NormalStore::~NormalStore() {
    if (data_) munmap(const_cast<char*>(data_), size_);
}

NormalStore::Normals NormalStore::find(uint64_t file, size_t corners) const {
    for (size_t i = 0; i < parts_; ++i) {
        Part part;
        std::memcpy(&part, data_ + sizeof(Header) + i * sizeof part, sizeof part);
        if (part.file != file || part.corners != corners) continue;
        if (part.begin > size_ || part.size > size_ - part.begin || part.begin % 8 != 0) return {};
        if (part.normals > corners || part.size != part.normals * 12 + corners * indexBytes(part.normals)) return {};
        const char* const normals = data_ + part.begin;
        if (fingerprint(normals, part.size) != part.check) return {};
        const char* const numbers = normals + part.normals * 12;
        const bool two = indexBytes(part.normals) == 2;
        return {reinterpret_cast<const float*>(normals), two ? reinterpret_cast<const uint16_t*>(numbers) : nullptr,
                two ? nullptr : reinterpret_cast<const uint32_t*>(numbers)};
    }
    return {};
}

bool NormalStore::write(const std::string& path, const std::map<std::string, Mesh>& meshes, std::string& error) {
    struct Hash {
        size_t operator()(const std::array<uint32_t, 3>& n) const { return fingerprint(reinterpret_cast<const char*>(n.data()), 12); }
    };
    std::vector<Part> parts;
    std::string body;
    for (const auto& [name, mesh] : meshes) {
        std::unordered_map<std::array<uint32_t, 3>, uint32_t, Hash> numbers;
        std::vector<uint32_t> which;
        std::string packed;
        for (size_t at = 0; at < mesh.vertices.size(); at += 6) {
            std::array<uint32_t, 3> normal;
            std::memcpy(normal.data(), &mesh.vertices[at + 3], 12);
            const auto [found, added] = numbers.insert({normal, static_cast<uint32_t>(numbers.size())});
            if (added) packed.append(reinterpret_cast<const char*>(normal.data()), 12);
            which.push_back(found->second);
        }
        for (uint32_t number : which) packed.append(reinterpret_cast<const char*>(&number), indexBytes(numbers.size()));
        parts.push_back({mesh.fingerprint, fingerprint(packed.data(), packed.size()), body.size(), packed.size(), which.size(), numbers.size()});
        body += packed;
        body.resize((body.size() + 7) / 8 * 8);
    }
    const size_t before = sizeof(Header) + parts.size() * sizeof(Part);
    for (Part& part : parts) part.begin += before;
    Header header = {{}, 0, thisCode(), kCreaseDegrees, parts.size()};
    std::memcpy(header.magic, kMagic, sizeof kMagic);
    std::string all(reinterpret_cast<const char*>(&header), sizeof header);
    all.append(reinterpret_cast<const char*>(parts.data()), parts.size() * sizeof(Part));
    header.check = fingerprint(all.data() + kChecked, all.size() - kChecked);
    std::memcpy(&all[0], &header, sizeof header);
    all += body;
    // A simulator that is starting meanwhile sees the old file or the new one, whole.
    const std::string unfinished = path + "." + std::to_string(getpid()) + ".new";
    std::ofstream file(unfinished, std::ios::binary);
    file.write(all.data(), static_cast<std::streamsize>(all.size()));
    file.close();
    std::error_code failed;
    if (file) std::filesystem::rename(unfinished, path, failed);
    if (!file || failed) {
        error = "cannot write " + path;
        return false;
    }
    return true;
}

bool loadParts(std::map<std::string, Mesh>& meshes, const NormalStore& store, int& computed, std::string& error) {
    struct Job {
        const std::string* path;
        Mesh* mesh;
        uintmax_t size;
        std::string error;
    };
    std::vector<Job> jobs;
    for (auto& [path, mesh] : meshes) {
        std::error_code failed;
        const uintmax_t size = std::filesystem::file_size(path, failed);
        jobs.push_back({&path, &mesh, failed ? 0 : size, ""});
    }
    std::vector<Job*> order;
    for (Job& job : jobs) order.push_back(&job);
    std::stable_sort(order.begin(), order.end(), [](const Job* a, const Job* b) { return a->size > b->size; });
    std::atomic<size_t> next{0};
    std::atomic<int> missing{0};
    auto work = [&] {
        for (size_t i; (i = next++) < order.size();) {
            Job& job = *order[i];
            bool smooth = false;
            if (!loadStl(*job.path, *job.mesh, job.error, &store, &smooth) || smooth) continue;
            smoothNormals(*job.mesh, kCreaseDegrees);
            ++missing;
        }
    };
    std::vector<std::thread> workers;
    // Reading is mostly a matter of memory, and more than four get in each other's way.
    const size_t threads = std::min<size_t>(jobs.size(), 4);
    for (size_t i = 1; i < threads; ++i) workers.emplace_back(work);
    work();
    for (std::thread& worker : workers) worker.join();
    computed = missing;
    for (const Job& job : jobs) {
        if (job.error.empty()) continue;
        error = job.error;
        return false;
    }
    return true;
}
