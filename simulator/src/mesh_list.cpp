#include "mesh_list.h"

#include <utility>

int MeshList::add(Entry entry) {
    const std::lock_guard<std::mutex> lock(mutex_);
    entries_.push_back(std::move(entry));
    return static_cast<int>(entries_.size()) - 1;
}

int MeshList::add(Mesh mesh) {
    return add(Entry{std::make_shared<const Mesh>(std::move(mesh)), nullptr});
}

MeshHandle MeshList::addWhileUsed(Entry entry) {
    const auto removeFromList = [this](const int* index) {
        remove(*index);
        delete index;
    };
    return MeshHandle(new int(add(std::move(entry))), removeFromList);
}

MeshHandle MeshList::addWhileUsed(Mesh mesh) {
    return addWhileUsed(Entry{std::make_shared<const Mesh>(std::move(mesh)), nullptr});
}

MeshHandle MeshList::addWhileUsed(std::shared_ptr<const ReadyMesh> ready) {
    const std::shared_ptr<const Mesh> mesh(ready, &ready->mesh);
    return addWhileUsed(Entry{mesh, std::move(ready)});
}

void MeshList::remove(int index) {
    Entry freedAfterUnlocking;
    const std::lock_guard<std::mutex> lock(mutex_);
    std::swap(freedAfterUnlocking, entries_[index]);
}

bool MeshList::has(int index) const {
    const std::lock_guard<std::mutex> lock(mutex_);
    return entries_[index].mesh != nullptr;
}

const Mesh& MeshList::operator[](size_t index) const {
    const std::lock_guard<std::mutex> lock(mutex_);
    return *entries_[index].mesh;
}

std::shared_ptr<const ReadyMesh> MeshList::readyIfAny(int index) const {
    const std::lock_guard<std::mutex> lock(mutex_);
    return entries_[index].readyIfAny;
}
