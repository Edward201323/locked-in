#pragma once

#include <map>
#include <memory>
#include <string>
#include <vector>

#include "scene.h"
#include "styles/style.h"

class Renderer {
public:
    explicit Renderer(const pathtracer::Settings& tracing) : tracing_(tracing) {}

    bool setStyle(const std::string& name, std::string& error);

    const std::string& style() const { return name_; }

    int addMesh(const Mesh& mesh);
    const std::vector<SceneMesh>& meshes() const { return meshes_; }

    void render(int width, int height, double seconds, const Scene& scene, const std::vector<DrawItem>& items);
    // Ahead of time, so that any other style can be switched to at once. What takes long is done in the background.
    void getReady(int width, int height, const Scene& scene, const std::vector<DrawItem>& items);
    // Nobody sees the picture from now on, until the next render().
    void rest() { ready_.at(name_)->rest(); }
    // Of a style whose pictures are taken in the background; of others there is none.
    const Progress* progress() const { return ready_.at(name_)->progress(); }

    std::vector<unsigned char> readPixels(int width, int height);

    void readForFilm(int width, int height, std::vector<unsigned char>& pixels);

private:
    bool prepare(const std::string& name, std::string& error);

    const pathtracer::Settings& tracing_;
    std::vector<SceneMesh> meshes_;  // before the styles, which may use them until they end
    std::map<std::string, std::unique_ptr<Style>> ready_;
    std::string name_;
    long frames_ = 0;
};
