#pragma once

#include <array>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include "engine.h"

namespace pathtracer {

class MetalPreview;

// Pictures of what the window shows, taken by the graphics chip in the background while the window goes on being drawn. The window says
// what it shows now and picks up what is ready; no call here waits for the tracer, only the destructor does.
class Job {
public:
    struct Print {
        long moment = 0;                       // the number ask() gave for what this is a picture of
        int width = 0, height = 0;             // may be smaller than the view that was asked for, and differ from print to print
        // Blue, green, red and one byte more, the top row first. Before a refined print is clean some of the preview is still in it.
        std::vector<unsigned char> forScreen;
        double samples = 0;                    // for each pixel of the full size, on average
        double doneAt = 0;                     // seconds since that ask()
        bool preview = false;                  // made in a hurry, while things move
        bool clean = false;                    // the last one of its moment: it does not get better any more
    };
    using Setup = std::function<std::shared_ptr<const World>()>;

    explicit Job(const Settings& settings);
    // Lets go of the chip and ends the thread. That takes a few hundredths of a second, unless the programs are being compiled or shapes
    // are being taken in just then: that is finished first.
    ~Job();

    // Ahead of time, in the background: compiles the programs and takes in the shapes of what `setup` returns.
    void getReady(Setup setup);
    // From now on, pictures of this. `view` has the full size of the window's 3D part, in pixels. `setup` is called in the background,
    // never two at once. Called again before anything came of it, the newest counts and the ones between are left out; but a preview
    // that was begun is finished and handed out (unless the size changed), or none would ever come while things move.
    // Nobody has to say that things have stopped: when no ask() has come for a moment, the picture is sharpened, and then refined
    // until it is clean. If they keep coming far apart, as things move slowly, only sharp ones are handed out.
    long ask(Setup setup, const View& view);
    // Nobody looks (another style was picked, the window is put away): no more work after the piece the chip has now, and what was not
    // handed out by then never is. After ten seconds of that the memory for the pictures is given back, a gigabyte or more for a large
    // window. ask() goes on, and then the first picture takes a little longer.
    void rest();
    // The newest print, if there is one that was not handed out yet. What `print` held before is written over by one of the next, so
    // whoever passes the same one every time saves the memory from being given back and fetched anew.
    bool take(Print& print);
    // Why there is no picture at all of what was asked for, not even a preview; or empty. A Mac that cannot, and SO101_NO_METAL, stay that
    // way. A chip that gave up twice on one picture is left alone for two seconds. Then it is tried again, with the newest that was asked
    // for by then, and so on until it works or rest() is called. Nobody has to ask again: what is asked for meanwhile is kept, and a view
    // that stands still comes back.
    // If there is a preview, but the chip gives up on what is better, that is no trouble: the best there is stays, nothing worse is handed
    // out of that moment, and the better picture is tried again.
    // In both cases the first try comes after two seconds, and as long as nothing works each waits twice as long as the one before, at most
    // thirty seconds. An ask() begins anew with two. Its previews come at once, but nothing is refined within two seconds of a failure.
    std::string trouble() const;
    // There is a picture of what was asked for last, but the chip has given up on a better one at least twice in a row. It is tried on and
    // on all the same; this is for whoever does not want to wait for ever.
    bool stuck() const;

private:
    using Clock = std::chrono::steady_clock;
    struct Wish {
        Setup setup;
        View view;
        long moment;
        Clock::time_point askedAt;
        bool begins;  // a movement: nothing was asked for in a while
    };

    void run();
    void getReadyNow(const Setup& setup);
    std::shared_ptr<const World> takeWorld(const Wish& wish);  // null, and trouble_ is set, if there is no chip for it
    // These leave early if they are told to, and set trouble_ if the chip gave up. If a preview says true it was handed out, or held back
    // because a sharp one comes at once.
    bool takePreview(const Wish& wish, const std::shared_ptr<const World>& world, bool moving);
    // All that comes when things have stopped, until it is clean or nobody wants it any more.
    void finish(const Wish& wish, const std::shared_ptr<const World>& world);
    // False if the chip gave up. `shown`: how many samples the best print has that was handed out.
    bool refine(const Wish& wish, const std::shared_ptr<const World>& world, double& shown);
    bool handOut(const Wish& wish, bool preview);  // print_, unless nobody wants it any more
    bool movesSlowly();  // and then a hurried picture is not to be shown. Waits a little, as faster things would have the window ask again
    // Trouble, unless there is a picture of it already. And the wish is kept, unless there is a newer one or a rest().
    void giveUp(const Wish& wish, const std::string& why);

    const Settings settings_;
    std::unique_ptr<MetalPreview> preview_;  // these two only the worker uses
    Print print_;                            // being filled; its memory goes round between here, newest_ and the window

    mutable std::mutex mutex_;       // for all that follows
    std::condition_variable news_;   // there is something to do, or to stop doing
    std::optional<Setup> ahead_;     // what getReady() was given
    std::optional<Wish> wish_;       // the newest, while nothing has been begun of it
    long moments_ = 0, shown_ = 0;   // the last that was asked for, and of which there was a print
    Clock::time_point lastAsked_;
    std::array<Clock::duration, 3> gaps_{};  // between the last times, the newest at the end
    bool slow_ = false;              // those are long, so things move slowly; or they have begun to move just now
    Print newest_;
    bool isNew_ = false;
    bool fresh_ = false;             // a print was handed out that is still of use
    std::string trouble_;
    bool forGood_ = false;           // the trouble does not go away
    std::optional<Clock::time_point> restsSince_;  // the first rest() after the last ask()
    bool holds_ = false;             // memory for pictures
    Clock::time_point gaveUpAt_;
    int failures_ = 0;               // in a row
    Clock::time_point nextTry() const;
    int askedWidth_ = 0, askedHeight_ = 0;
    // The worker looks at these between two pieces of work for the chip.
    std::atomic<bool> quit_{false};
    std::atomic<bool> moved_{false};     // what is being refined is not what the window shows any more
    std::atomic<bool> tooLate_{false};   // and things move too fast to wait for a sharp preview of it
    std::atomic<bool> unwanted_{false};  // and a preview would be of no use at all

    std::thread thread_;  // the last, so that everything is there when it starts
};

}
