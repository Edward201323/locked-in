#pragma once

#include <map>
#include <memory>
#include <string>
#include <vector>

#include "scene.h"
#include "styles/style.h"

class Renderer {
public:
    bool setStyle(const std::string& name, std::string& error);
    // Gets a style ready to draw without switching to it.
    bool prepare(const std::string& name, std::string& error);

    const std::string& style() const { return name_; }

    int addMesh(const Mesh& mesh);
    const std::vector<SceneMesh>& meshes() const { return meshes_; }

    void render(int width, int height, double seconds, const Scene& scene, const std::vector<DrawItem>& items);
    // The same in a style that prepare() has got ready, into another framebuffer than the window's.
    void renderInto(unsigned int output, const std::string& style, int width, int height, double seconds, const Scene& scene,
                    const std::vector<DrawItem>& items);

    std::vector<unsigned char> readPixels(int width, int height);

    void readForFilm(int width, int height, std::vector<unsigned char>& pixels);

private:
    std::vector<SceneMesh> meshes_;
    std::map<std::string, std::unique_ptr<Style>> ready_;
    std::string name_;
    long frames_ = 0;
};
