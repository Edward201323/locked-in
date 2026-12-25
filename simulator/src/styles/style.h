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
    const Scene& scene;
    const std::vector<DrawItem>& items;
    const std::vector<SceneMesh>& meshes;
    const pathtracer::Settings& tracing;
};

struct Progress {
    enum class State { Waiting, Moving, Refining, Done, Failed };
    State state = State::Waiting;
    long asked = 0;
    long moment = 0;
    int width = 0;
    double samples = 0;
    double ms = 0;
    std::string trouble;
    bool stuck = false;
};

class Style {
public:
    virtual ~Style() = default;
    virtual bool init(std::string& error) = 0;
    virtual void render(const Frame& frame) = 0;
    virtual bool ready(const Frame&) { return true; }
    virtual const char* meanwhile() const { return nullptr; }
    virtual void getReady(const Frame&) {}
    virtual void rest() {}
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
