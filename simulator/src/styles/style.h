#pragma once

#include <memory>
#include <string>
#include <vector>

#include "../scene.h"

namespace pathtracer {
struct Settings;
}

struct Frame {
    int width, height;
    unsigned int output;  // Multisampled, so glBlitFramebuffer() cannot copy a picture into it.
    double seconds;
    long number;
    const SceneView& scene;
    const std::vector<DrawItem>& items;
    const std::vector<Mesh>& meshes;
    const pathtracer::Settings& tracing;
};

struct Progress {
    enum class State { Waiting, Moving, Refining, Done, Failed };
    State state = State::Waiting;
    long requestedPictureNumber = 0;
    long shownPictureNumber = 0;
    int shownWidthPixels = 0;
    double samplesPerPixel = 0;
    double millisecondsUntilShown = 0;
    std::string failureReason;
    bool stuck = false;
};

class Style {
public:
    virtual ~Style() = default;
    virtual bool init(std::string& error) = 0;
    virtual void render(const Frame& frame) = 0;
    virtual bool hasPictureFor(const Frame&) { return true; }
    virtual const char* styleShownWhileWaiting() const { return nullptr; }
    virtual void prepareInBackground(const Frame&) {}
    virtual void pauseWhileHidden() {}
    virtual const Progress* progress() const { return nullptr; }
};

struct StyleEntry {
    const char* name;
    const char* label;
    int order;
    std::unique_ptr<Style> (*make)();
};

struct RegisterStyle {
    explicit RegisterStyle(const StyleEntry& entry);
};

std::vector<StyleEntry> allStyles();
const StyleEntry* findStyle(const std::string& name);
std::string styleNames();
