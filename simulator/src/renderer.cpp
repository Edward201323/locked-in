#include "renderer.h"

#include <algorithm>
#include <utility>

#include "styles/gl_tools.h"

bool Renderer::setStyle(const std::string& name, std::string& error) {
    if (!prepare(name, error)) return false;
    name_ = name;
    return true;
}

bool Renderer::prepare(const std::string& name, std::string& error) {
    const StyleEntry* entry = findStyle(name);
    if (!entry) {
        error = "There is no style called " + name + ". The styles are: " + styleNames() + ".";
        return false;
    }
    if (!ready_.count(name)) {
        std::unique_ptr<Style> style = entry->make();
        resetState();
        const bool ok = style->init(error);
        resetState();
        if (!ok) {
            error = "The style " + name + " could not start: " + error;
            return false;
        }
        ready_[name] = std::move(style);
    }
    return true;
}

int Renderer::addMesh(const Mesh& mesh) {
    SceneMesh gpu;
    gpu.shape = mesh;
    gpu.vertexCount = static_cast<int>(mesh.vertices.size() / 6);
    glGenVertexArrays(1, &gpu.vertexArray);
    glGenBuffers(1, &gpu.vertexBuffer);
    glBindVertexArray(gpu.vertexArray);
    glBindBuffer(GL_ARRAY_BUFFER, gpu.vertexBuffer);
    glBufferData(GL_ARRAY_BUFFER, mesh.vertices.size() * sizeof(float), mesh.vertices.data(), GL_STATIC_DRAW);
    const int stride = 6 * sizeof(float);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, stride, nullptr);
    glEnableVertexAttribArray(1);
    glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, stride, reinterpret_cast<void*>(3 * sizeof(float)));
    glBindVertexArray(0);
    meshes_.push_back(std::move(gpu));
    return static_cast<int>(meshes_.size()) - 1;
}

void Renderer::render(int width, int height, double seconds, const Scene& scene, const std::vector<DrawItem>& items) {
    renderInto(0, name_, width, height, seconds, scene, items);
}

void Renderer::renderInto(unsigned int output, const std::string& style, int width, int height, double seconds, const Scene& scene,
                          const std::vector<DrawItem>& items) {
    resetState();
    ready_.at(style)->render({width, height, output, seconds, frames_++, scene, items, meshes_});
    resetState();
}

std::vector<unsigned char> Renderer::readPixels(int width, int height) {
    std::vector<unsigned char> bottomUp(static_cast<size_t>(width) * height * 3);
    glPixelStorei(GL_PACK_ALIGNMENT, 1);
    glReadBuffer(GL_BACK);
    glReadPixels(0, 0, width, height, GL_RGB, GL_UNSIGNED_BYTE, bottomUp.data());
    std::vector<unsigned char> image(bottomUp.size());
    const size_t rowBytes = static_cast<size_t>(width) * 3;
    for (int y = 0; y < height; ++y) {
        std::copy_n(&bottomUp[(height - 1 - y) * rowBytes], rowBytes, &image[y * rowBytes]);
    }
    return image;
}

void Renderer::readForFilm(int width, int height, std::vector<unsigned char>& pixels) {
    pixels.resize(static_cast<size_t>(width) * height * 4);
    glPixelStorei(GL_PACK_ALIGNMENT, 4);
    glReadBuffer(GL_BACK);
    glReadPixels(0, 0, width, height, GL_BGRA, GL_UNSIGNED_BYTE, pixels.data());
}
