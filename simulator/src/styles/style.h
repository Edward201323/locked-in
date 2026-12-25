#pragma once

#include <memory>
#include <string>
#include <vector>

#include "../scene.h"

namespace pathtracer {
struct Settings;
}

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
    const pathtracer::Settings& tracing;  // --trace-samples and its like, for a style that traces
};

// How far a style has got whose pictures are taken in the background and do not come with the frame they are for.
struct Progress {
    enum class State { Waiting, Moving, Refining, Done, Failed };
    State state = State::Waiting;  // while it is waiting or has failed, the style it names with meanwhile() is on screen
    long asked = 0;                // the moments it has asked for a picture of are numbered from 1; this is the last one
    long moment = 0;               // the one that the picture on screen shows; 0: there is none
    int width = 0;                 // of that picture, in pixels
    double samples = 0, ms = 0;    // of the last picture: paths for each pixel, and how long after it was asked for it was there
    std::string trouble;           // why it cannot take pictures
    bool stuck = false;            // refining, but that has failed again and again: a better picture than the one on screen may never come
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

    // The rest is for styles whose pictures are taken in the background. ready() comes before every render(). If it says no, there
    // is nothing yet to show for this frame, and the style that meanwhile() names draws it instead.
    virtual bool ready(const Frame&) { return true; }
    virtual const char* meanwhile() const { return nullptr; }
    virtual void getReady(const Frame&) {}  // ahead of time, while another style is on screen
    virtual void rest() {}                  // nobody sees it from now on, until the next ready()
    virtual const Progress* progress() const { return nullptr; }
};

struct StyleEntry {
    const char* name;
    const char* label;
    int order;
    std::unique_ptr<Style> (*make)();
};

// A style adds itself to the list with one of these at the end of its .cpp file, so a new one needs only its folder.
struct RegisterStyle {
    explicit RegisterStyle(const StyleEntry& entry);
};

std::vector<StyleEntry> allStyles();
const StyleEntry* findStyle(const std::string& name);
std::string styleNames();
