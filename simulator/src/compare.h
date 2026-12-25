#pragma once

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
class Comparison {
public:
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
    Drawn draw(Renderer& renderer, const Scene& scene, const std::vector<DrawItem>& items, int width, int height);
    // Whether the pictures on screen are of the moment before, because the new ones are not there yet.
    bool behind() const { return on_ && pending_ && tracedThere_; }

    // The rest is in points, counted from the top left of a view of `width` x `height`. `held`: the button is down and went
    // down over the view, not over a menu.
    void mouse(double x, double y, bool held, double width, double height);
    void wheel(double x, double y, double notches, double width, double height);
    bool nearLine() const { return nearLine_; }
    // Shows the whole picture of one side, or of the other. Held down for longer than a tap it goes back when let go.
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
    double middleOfArm(const Renderer& renderer) const;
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
    std::vector<unsigned char> traced_;  // empty while there is only a preview
    double takenAt_ = 0, jobAt_ = 0;
    double samples_ = 0, seconds_ = 0;
    bool preview_ = true, clean_ = true;
    long started_ = 0, finished_ = 0, cancelled_ = 0;

    double line_ = 0.5, slidFrom_ = -10;
    Side side_ = Side::Both, sideBefore_ = Side::Both;
    double flippedAt_ = 0;
    bool flipDown_ = false;
    double zoom_ = 1, centreX_ = 0.5, centreY_ = 0.5;  // of the picture, from 0 to 1 from the top left
    bool nearLine_ = false, wasHeld_ = false, movesLine_ = false;
    double lastX_ = 0, lastY_ = 0, pressedAt_ = -10;
};
