#include <cstdio>

#include "normalstore.h"

int main(int argc, char** argv) {
    if (argc < 2) {
        std::fprintf(stderr, "Use: make_normals STORE FILE.stl ...\n");
        return 2;
    }
    std::map<std::string, Mesh> meshes;
    for (int i = 2; i < argc; ++i) meshes.emplace(argv[i], Mesh());
    const NormalStore nothingStored;
    int partsNotInStore = 0;
    std::string error;
    if (!loadParts(meshes, nothingStored, partsNotInStore, error) || !NormalStore::write(argv[1], meshes, error)) {
        std::fprintf(stderr, "%s\n", error.c_str());
        return 1;
    }
    std::printf("Stored the normals of %zu parts in %s\n", meshes.size(), argv[1]);
}
