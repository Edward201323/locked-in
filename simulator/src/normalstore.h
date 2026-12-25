#pragma once

#include <cstddef>
#include <map>
#include <string>

#include "stl.h"

const double kCreaseDegrees = 35;

class NormalStore {
public:
    explicit NormalStore(const std::string& path);
    ~NormalStore();
    NormalStore(const NormalStore&) = delete;
    NormalStore& operator=(const NormalStore&) = delete;

    bool applyTo(Mesh& mesh) const;

    static bool write(const std::string& path, const std::map<std::string, Mesh>& meshes, std::string& error);

private:
    const char* data_ = nullptr;
    size_t size_ = 0, partCount_ = 0;
};

bool loadParts(std::map<std::string, Mesh>& meshes, const NormalStore& store, int& computed, std::string& error);
