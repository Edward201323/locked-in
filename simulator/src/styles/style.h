#pragma once

#include <memory>
#include <string>
#include <vector>

#include "../scene.h"

// One frame for a style to draw. `output` is the framebuffer the picture has to end up in: 8 bits a channel, with
// depth, multisampled 4x. A style may draw straight into it, or through buffers of its own and copy the result there
// with a full-screen triangle (glBlitFramebuffer cannot write to a multisampled target).
struct Frame {
    int width, height;
    unsigned int output;
    double seconds;
    long number;
    const Scene& scene;
    const std::vector<DrawItem>& items;
    const std::vector<SceneMesh>& meshes;
};

// How the scene looks. A style owns everything between the scene and the pixels: shaders, passes, buffers, lights, sky,
// floor and materials. What it has to keep is where things are: the camera in `scene`, the arm, and the platform the
// arm stands on, because the mouse and the table limit work from those.
//
// init() runs once, the first time the style is picked. Before every render() the OpenGL state is put back to the one
// resetState() describes, and again after it, so nothing a style leaves switched on reaches the menu.
class Style {
public:
    virtual ~Style() = default;
    virtual bool init(std::string& error) = 0;
    virtual void render(const Frame& frame) = 0;
};

struct StyleEntry {
    const char* name;
    const char* label;
    int order;
    std::unique_ptr<Style> (*make)();
    bool tableGrid = false;  // whether it can draw Scene::tableGrid
};

// A style adds itself to the list with one of these at the end of its .cpp file, so a new one needs only its folder.
struct RegisterStyle {
    explicit RegisterStyle(const StyleEntry& entry);
};

std::vector<StyleEntry> allStyles();
const StyleEntry* findStyle(const std::string& name);
std::string styleNames();
