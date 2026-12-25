#include "renderer.h"

#include <algorithm>
#include <utility>

#include "styles/gl_tools.h"

bool Renderer::setStyle(const std::string& name, std::string& error) {
    if (!prepare(name, error)) return false;
    if (!name_.empty() && name_ != name) pauseWhileHidden();
    name_ = name;
    return true;
}

bool Renderer::prepare(const std::string& name, std::string& error) {
    const StyleEntry* entry = findStyle(name);
    if (!entry) {
        error = "There is no style called " + name + ". The styles are: " + styleNames() + ".";
        return false;
    }
    if (!startedStyles_.count(name)) {
        std::unique_ptr<Style> style = entry->make();
        resetState();
        const bool ok = style->init(error);
        resetState();
        if (!ok) {
            error = "The style " + name + " could not start: " + error;
            return false;
        }
        if (style->styleShownWhileWaiting() && !prepare(style->styleShownWhileWaiting(), error)) return false;
        startedStyles_[name] = std::move(style);
    }
    return true;
}

int Renderer::addMesh(const Mesh& mesh) {
    meshes_.push_back(mesh);
    return static_cast<int>(meshes_.size()) - 1;
}

void Renderer::render(int width, int height, double seconds, const SceneView& scene,
                      const std::vector<DrawItem>& items) {
    const Frame frame{width, height, 0, seconds, frames_++, scene, items, meshes_, tracing_};
    Style* style = startedStyles_.at(name_).get();
    resetState();
    if (!style->hasPictureFor(frame)) {
        style = startedStyles_.at(style->styleShownWhileWaiting()).get();
        resetState();
    }
    style->render(frame);
    resetState();
}

void Renderer::prepareOtherStyles(int width, int height, const SceneView& scene, const std::vector<DrawItem>& items) {
    for (const StyleEntry& entry : allStyles()) {
        std::string ignoredError;
        if (entry.name == name_ || !prepare(entry.name, ignoredError)) continue;
        resetState();
        startedStyles_.at(entry.name)->prepareInBackground({width, height, 0, 0, frames_, scene, items, meshes_,
                                                            tracing_});
        resetState();
    }
}

std::vector<unsigned char> Renderer::readTopDownRgb(int width, int height) {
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

void Renderer::readBottomUpBgra(int width, int height, std::vector<unsigned char>& pixels) {
    pixels.resize(static_cast<size_t>(width) * height * 4);
    glPixelStorei(GL_PACK_ALIGNMENT, 4);
    glReadBuffer(GL_BACK);
    glReadPixels(0, 0, width, height, GL_BGRA, GL_UNSIGNED_BYTE, pixels.data());
}
