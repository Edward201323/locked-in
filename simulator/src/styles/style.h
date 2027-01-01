#pragma once

#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "../mesh_list.h"
#include "../scene.h"

namespace pathtracer {
struct Settings;
}

struct PixelRect {
    int left = 0, bottom = 0;
    int width = 0, height = 0;
};

struct PixelSize {
    int width = 0, height = 0;
};

struct Frame {
    int width, height;
    double seconds;
    long number;
    const SceneView& scene;
    const std::vector<DrawItem>& items;
    const MeshList& meshes;
    const pathtracer::Settings& tracing;
    int left = 0, bottom = 0;
    PixelSize view{width, height};

    PixelRect place() const { return {left, bottom, width, height}; }
};

struct Progress {
    enum class State { Waiting, Moving, Refining, RefiningFailed, Done, Failed };
    State state = State::Waiting;
    long requestedPictureNumber = 0;
    long shownPictureNumber = 0;
    int shownWidthPixels = 0;
    double samplesPerPixel = 0;
    double millisecondsUntilShown = 0;
    bool isDrawnWhenPictureCame = false;
    std::optional<PixelRect> placeOfPictureBefore;
    std::string failureReason;
};

class Style {
public:
    virtual ~Style() = default;
    virtual bool init(std::string& error) = 0;
    virtual void render(const Frame& frame) = 0;
    virtual void updatePicture(const Frame&) {}
    virtual bool hasPictureFor(const Frame&) const { return true; }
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
