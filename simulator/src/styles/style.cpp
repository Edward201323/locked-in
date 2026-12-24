#include "style.h"

#include <algorithm>

namespace {

std::vector<StyleEntry>& registered() {
    static std::vector<StyleEntry> entries;
    return entries;
}

}

RegisterStyle::RegisterStyle(const StyleEntry& entry) {
    std::vector<StyleEntry>& entries = registered();
    const auto after = std::find_if(entries.begin(), entries.end(), [&](const StyleEntry& e) { return e.order > entry.order; });
    entries.insert(after, entry);
}

std::vector<StyleEntry> allStyles() {
    return registered();
}

const StyleEntry* findStyle(const std::string& name) {
    for (const StyleEntry& entry : registered()) {
        if (name == entry.name) return &entry;
    }
    return nullptr;
}

std::string styleNames() {
    std::string names;
    for (const StyleEntry& entry : registered()) names += (names.empty() ? "" : ", ") + std::string(entry.name);
    return names;
}
