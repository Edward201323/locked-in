#pragma once

#include <map>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "mesh_list.h"
#include "scene.h"
#include "styles/style.h"

class Renderer {
public:
    explicit Renderer(const pathtracer::Settings& tracing) : tracing_(tracing) {}

    bool setStyle(const std::string& name, std::string& error);

    const std::string& style() const { return name_; }

    int addMesh(Mesh mesh) { return meshes_.add(std::move(mesh)); }
    MeshList& meshes() { return meshes_; }
    const MeshList& meshes() const { return meshes_; }

    void render(const PixelRect& place, PixelSize view, double seconds, const SceneView& scene, const std::vector<DrawItem>& items);
    void prepareOtherStyles(int width, int height, const SceneView& scene, const std::vector<DrawItem>& items);
    void pauseWhileHidden() { startedStyles_.at(name_)->pauseWhileHidden(); }
    const Progress* progress() const { return startedStyles_.at(name_)->progress(); }

    std::vector<unsigned char> readTopDownRgb(const PixelRect& place);
    std::vector<unsigned char> readTopDownRgb(int width, int height) { return readTopDownRgb({0, 0, width, height}); }

    void readBottomUpBgra(int width, int height, std::vector<unsigned char>& pixels);

private:
    bool prepare(const std::string& name, std::string& error);

    const pathtracer::Settings& tracing_;
    // Declare it before startedStyles_: the styles use its meshes until they are destroyed.
    MeshList meshes_;
    std::map<std::string, std::unique_ptr<Style>> startedStyles_;
    std::string name_;
    long frames_ = 0;
};
