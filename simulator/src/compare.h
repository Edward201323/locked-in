#pragma once

#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "pathtracer/job.h"
#include "pathtracer/studio_set.h"
#include "renderer.h"
#include "scene.h"
#include "ui.h"

// The Compare button: the view in the Studio style on the left, the same view path-traced on the right, and a line between
// them to drag. Both sides always show the same moment. When the arm, the camera or the window changes, both are taken anew:
// the traced side at once as a rough preview, and once things keep still, better and better until it is clean. The window
// never waits long for that: if the preview takes its time, both sides stay as they were, and it is written on them.
//
// At first the line goes once across the arm and back to where it rests, because an eye sees a change before it sees a difference.
class Comparison {
public:
    // How the traced side is taken: `onChip` asks for the graphics chip.
    Comparison(const pathtracer::Settings& settings, bool onChip) : settings_(settings), onChip_(onChip) {}
    ~Comparison();

    // Does ahead of time what the first press would have to wait for, the arm's shapes in the background.
    void getReady(const Renderer& renderer, const std::vector<DrawItem>& items);

    // False, with a reason, if the Studio style is not there or does not start.
    bool start(Renderer& renderer, std::string& error);
    void stop();
    bool on() const { return on_; }
    // Takes both sides anew even though nothing has moved.
    void again() { stale_ = true; }

    // Draws the comparison into the window's framebuffer in place of the 3D view, `width` x `height` pixels from the lower left.
    struct Drawn {
        bool begun = false;  // both sides are being taken anew, of what this was given
        bool shown = false;  // the pictures last begun are the ones on screen now
    };
    // `forSaving`: both sides, whatever flip() has done, and the line where it rests.
    Drawn draw(Renderer& renderer, const Scene& scene, const std::vector<DrawItem>& items, int width, int height, bool forSaving);
    // Whether the pictures on screen are of the moment before, because the new ones are not there yet.
    bool behind() const { return on_ && pending_ && tracedThere_; }

    // The rest is in points, counted from the top left of a view of `width` x `height`. `held`: the button is down and went
    // down over the view, not over a menu.
    void mouse(double x, double y, bool held, double width, double height);
    // Whether the button is held for something here. If not, dragging turns the camera, as without a comparison.
    bool holdsMouse() const { return wasHeld_ && (movesLine_ || zoom_ > 1); }
    void wheel(double x, double y, double notches, double width, double height);
    bool nearLine() const { return nearLine_; }
    // Each tap shows the next: the whole traced picture, the whole of Studio's, both. Held down for longer than a tap it goes
    // back when let go.
    void flip(bool down);
    void wholePicture();  // ends zooming

    // The line, what the sides are, and below them what one can do. True if its Close button was pressed. `forSaving` leaves out
    // what only makes sense on the screen.
    bool drawOver(Ui& ui, double width, double height, bool forSaving);

    // The two pictures as they are now, three bytes for each pixel from the top left. False if the traced one is only a preview.
    bool pictures(std::vector<unsigned char>& studio, std::vector<unsigned char>& traced, int& width, int& height) const;

    enum class State { Off, Tracing, Refining, Done };
    State state() const;
    double samples() const { return samples_; }  // for each pixel, in the picture shown
    double seconds() const { return seconds_; }  // from pressing the button, or the last change, to the picture shown
    double line() const { return line_; }        // where it is, from 0 to 1
    bool sweeping() const;                       // whether it is still on its way across the arm
    bool onChip() const { return tookOnChip_; }  // who took the picture shown
    const std::string& trouble() const { return trouble_; }  // why it was not the graphics chip, if it should have been
    double zoom() const { return zoom_; }
    const char* side() const { return side_ == Side::Both ? "both" : side_ == Side::Studio ? "studio" : "traced"; }
    long started() const { return started_; }
    long finished() const { return finished_; }
    long cancelled() const { return cancelled_; }

private:
    enum class Side { Both, Studio, Traced };

    bool makeProgram(std::string& error);
    bool changed(const Renderer& renderer, const Scene& scene, const std::vector<DrawItem>& items, int width, int height) const;
    void takeAnew(Renderer& renderer, const Scene& scene, const std::vector<DrawItem>& items, int width, int height);
    void showNewStudio();
    void show(const pathtracer::Job::Print& print);
    void moveLine();
    void keepInside();

    bool on_ = false, stale_ = false, fresh_ = false;
    bool pending_ = false;      // both sides were begun, and the traced one is not there yet
    bool tracedThere_ = false;  // there is a traced picture to show, of whichever moment
    unsigned int program_ = 0, noVertices_ = 0, tracedTexture_ = 0;
    struct Picture3D {
        unsigned int buffer = 0, texture = 0;
        int width = 0, height = 0;
    } studio_, nextStudio_;  // on screen, and what will be together with the next traced picture

    // The moment last begun.
    Scene scene_;
    std::vector<DrawItem> items_;
    int width_ = 0, height_ = 0;
    pathtracer::View view_{};

    pathtracer::StudioSet set_;
    std::thread gettingReady_;  // has set_ for itself while it runs, then job_ has
    pathtracer::Job job_;
    const pathtracer::Settings settings_;
    const bool onChip_;
    bool tookOnChip_ = false;
    std::string trouble_;
    std::vector<unsigned char> traced_;  // empty while there is only a preview
    double takenAt_ = 0, jobAt_ = 0;
    double samples_ = 0, seconds_ = 0;
    bool preview_ = true, clean_ = true;
    long started_ = 0, finished_ = 0, cancelled_ = 0;

    struct Rest {  // where the line belongs, and where the arm begins, from 0 to 1
        double line = 0.5, armFrom = 0.2;
    };
    static Rest restFor(const pathtracer::World& world, const pathtracer::View& view);
    std::mutex restMutex_;
    Rest nextRest_, rest_;  // of the moment last begun, worked out in the background, and of the one on screen
    double line_ = 0.5, lineMovedAt_ = 0;
    double sweptFrom_ = -10;    // when it set out across the arm
    bool lineIsMine_ = false;   // somebody has put it where it is, so it stays there
    double handAt_ = -10;       // when the mouse was last used here
    int shownWidth_ = 0, shownHeight_ = 0;  // of tracedTexture_
    Side side_ = Side::Both, sideBefore_ = Side::Both;
    double flippedAt_ = 0;
    bool flipDown_ = false;
    double zoom_ = 1, centreX_ = 0.5, centreY_ = 0.5;  // of the picture, from 0 to 1 from the top left
    bool nearLine_ = false, wasHeld_ = false, movesLine_ = false;
    double lastX_ = 0, lastY_ = 0, pressedAt_ = -10;
};
