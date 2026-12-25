// The traced look: the scene of the Studio style, with its light followed path by path by the graphics chip (src/pathtracer).
//
// No frame waits for that. Whenever what the window shows has changed, the tracer is asked for a picture of it, and every frame
// draws the newest one there is. So while things move the picture is a little behind, and once they stop it catches up and gets
// better until it is clean. Where there is no picture that fits, the Studio style is drawn instead.

#include <algorithm>
#include <cmath>
#include <deque>
#include <iterator>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "../../pathtracer/exposure.h"
#include "../../pathtracer/job.h"
#include "../../pathtracer/studio_set.h"
#include "../gl_tools.h"
#include "../studio/light_rig.h"
#include "../style.h"
#include "shaders.h"

namespace {

const double kMoved = 0.0006;  // metres. A real arm that stands still still trembles by a tick of its encoders
const size_t kMostMoments = 1000;
const double kStill = 0.05;    // seconds without a change after which nothing moves any more
// Bytes for the driver in one frame. A whole picture of a big window takes it up to 4 ms, this much half of that. A preview made while
// things move has to fit in, or it would be on its way for longer than it takes to make the next.
const int kMostAtOnce = 12 << 20;

// Previews differ in size from one to the next, and new memory for each would take longer than the picture itself. So there is
// memory for the whole view, and a smaller picture fills a corner of it.
struct Texture {
    unsigned int name = 0;
    int roomAcross = 0, roomDown = 0;
    int width = 0, height = 0;  // of the picture in it
};

class TracedStyle : public Style {
public:
    bool init(std::string& error) override;
    const char* meanwhile() const override { return "studio"; }
    void getReady(const Frame& frame) override;
    bool ready(const Frame& frame) override;
    void render(const Frame& frame) override;
    void rest() override;
    const Progress* progress() const override { return &progress_; }

private:
    // What a picture was asked for of, without the things in it.
    struct Moment {
        long number;
        Scene scene;
        int width, height;
    };

    pathtracer::Job& job(const Frame& frame);
    pathtracer::Job::Setup setupOf(const Frame& frame);
    bool changed(const Frame& frame) const;
    void ask(const Frame& frame);
    void fetch();
    void drawBall(const Frame& frame, const DrawItem& ball);

    unsigned int pictureProgram_ = 0, ballProgram_ = 0, noVertices_ = 0;
    Texture shown_, coming_;  // on screen, and the one the next picture goes into

    std::vector<DrawItem> items_;  // as they were when a picture was last asked for, without the marker
    std::deque<Moment> moments_;   // asked for, from the one on screen to the newest
    bool there_ = false;           // shown_ holds a picture of moments_.front()
    bool rested_ = false;
    double askedAt_ = 0;           // when that was, in the time of the frames
    bool preview_ = false, clean_ = false;  // of the picture on screen
    Progress progress_;

    pathtracer::Job::Print print_;  // the last one taken; the same one every time, so that its memory is used again
    Moment printOf_{};
    int rowsSent_ = 0;              // how much of it is in coming_ already
    bool sending_ = false;

    pathtracer::StudioSet set_;             // only used in the background, by the setups job_ was given
    std::unique_ptr<pathtracer::Job> job_;  // after all that its setups use, so that it ends before
};

bool TracedStyle::init(std::string& error) {
    pictureProgram_ = linkProgram(traced::kPictureVertex, traced::kPictureFragment, error);
    ballProgram_ = linkProgram(traced::kBallVertex, traced::kBallFragment, error);
    if (!pictureProgram_ || !ballProgram_) return false;
    glGenVertexArrays(1, &noVertices_);
    for (Texture* texture : {&shown_, &coming_}) {
        glGenTextures(1, &texture->name);
        glBindTexture(GL_TEXTURE_2D, texture->name);
        for (GLenum side : {GL_TEXTURE_WRAP_S, GL_TEXTURE_WRAP_T}) glTexParameteri(GL_TEXTURE_2D, side, GL_CLAMP_TO_EDGE);
        for (GLenum filter : {GL_TEXTURE_MIN_FILTER, GL_TEXTURE_MAG_FILTER}) glTexParameteri(GL_TEXTURE_2D, filter, GL_LINEAR);
    }
    return true;
}

pathtracer::Job& TracedStyle::job(const Frame& frame) {
    if (!job_) job_ = std::make_unique<pathtracer::Job>(frame.tracing);
    return *job_;
}

// The marker is not in the picture but drawn over it: so it keeps up with the mouse, and lighting it up needs no new picture.
bool isTraced(const DrawItem& item) {
    return item.role != Role::Marker;
}

pathtracer::Job::Setup TracedStyle::setupOf(const Frame& frame) {
    std::vector<DrawItem> items;
    std::copy_if(frame.items.begin(), frame.items.end(), std::back_inserter(items), isTraced);
    return [this, &meshes = frame.meshes, items = std::move(items), grid = frame.scene.tableGrid] { return set_.arrange(items, meshes, grid); };
}

void TracedStyle::getReady(const Frame& frame) {
    job(frame).getReady(setupOf(frame));
}

void TracedStyle::rest() {
    if (job_) job_->rest();
    rested_ = true, sending_ = false;
    progress_.state = Progress::State::Waiting, progress_.moment = 0, progress_.width = 0, progress_.stuck = false;
}

bool same(Vec3 a, Vec3 b) {
    return a.x == b.x && a.y == b.y && a.z == b.z;
}

// Whether the moment a picture was last asked for has passed.
bool TracedStyle::changed(const Frame& frame) const {
    if (moments_.empty()) return true;
    const Moment& last = moments_.back();
    const Scene &now = frame.scene, &before = last.scene;
    if (frame.width != last.width || frame.height != last.height || now.tableGrid != before.tableGrid) return true;
    if (!same(now.eye, before.eye) || !same(now.target, before.target) || now.verticalFov != before.verticalFov) return true;
    size_t i = 0;
    for (const DrawItem& item : frame.items) {
        if (!isTraced(item)) continue;
        if (i == items_.size()) return true;
        const DrawItem& old = items_[i++];
        if (item.mesh != old.mesh || item.role != old.role || !same(item.material.color, old.material.color)) return true;
        if (std::equal(item.model.m, item.model.m + 16, old.model.m)) continue;
        const Mesh& shape = frame.meshes[item.mesh].shape;
        for (int corner = 0; corner < 8; ++corner) {
            const Vec3 p{corner & 1 ? shape.high.x : shape.low.x, corner & 2 ? shape.high.y : shape.low.y, corner & 4 ? shape.high.z : shape.low.z};
            if (length(transformPoint(item.model, p) - transformPoint(old.model, p)) > kMoved) return true;
        }
    }
    return i != items_.size();
}

void TracedStyle::ask(const Frame& frame) {
    const Scene& scene = frame.scene;
    progress_.asked = job(frame).ask(setupOf(frame), pathtracer::viewOf(scene.eye, scene.target, scene.verticalFov, frame.width, frame.height));
    items_.clear();
    std::copy_if(frame.items.begin(), frame.items.end(), std::back_inserter(items_), isTraced);
    askedAt_ = frame.seconds;
    moments_.push_back({progress_.asked, scene, frame.width, frame.height});
    if (moments_.size() > kMostMoments) moments_.erase(moments_.begin() + 1);  // the first may be on screen
}

// Takes the newest picture and gives it to the driver, in the texture that is not on screen.
void TracedStyle::fetch() {
    // One that is on its way gets there first. If the next always took its place, none would ever get on screen while things move.
    if (!sending_ && job_->take(print_)) {
        const auto wanted = std::find_if(moments_.begin(), moments_.end(), [&](const Moment& m) { return m.number == print_.moment; });
        // After a rest a picture is begun again from nothing. The one on screen stays until there is a better one.
        const bool worse = there_ && !preview_ && wanted == moments_.begin() && print_.samples < progress_.samples && !print_.clean;
        sending_ = wanted != moments_.end() && !worse;
        rowsSent_ = 0;
        if (sending_) printOf_ = *wanted;
    }
    if (!sending_) return;

    glBindTexture(GL_TEXTURE_2D, coming_.name);
    glPixelStorei(GL_UNPACK_ALIGNMENT, 4);
    // Into the memory that is there already, and in the order the driver has it itself: that takes a tenth of the time.
    if (print_.width > coming_.roomAcross || print_.height > coming_.roomDown) {
        coming_.roomAcross = std::max({coming_.roomAcross, print_.width, printOf_.width});
        coming_.roomDown = std::max({coming_.roomDown, print_.height, printOf_.height});
        glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, coming_.roomAcross, coming_.roomDown, 0, GL_BGRA, GL_UNSIGNED_INT_8_8_8_8_REV, nullptr);
    }
    coming_.width = print_.width, coming_.height = print_.height;
    const int rows = std::min(print_.height - rowsSent_, std::max(1, kMostAtOnce / (print_.width * 4)));
    glTexSubImage2D(GL_TEXTURE_2D, 0, 0, rowsSent_, print_.width, rows, GL_BGRA, GL_UNSIGNED_INT_8_8_8_8_REV,
                    &print_.forScreen[static_cast<size_t>(rowsSent_) * print_.width * 4]);
    rowsSent_ += rows;
    if (rowsSent_ < print_.height) return;

    sending_ = false;
    std::swap(shown_, coming_);
    while (!moments_.empty() && moments_.front().number <= printOf_.number) moments_.pop_front();
    moments_.push_front(printOf_);
    there_ = true;
    preview_ = print_.preview, clean_ = print_.clean;
    progress_.samples = print_.samples, progress_.ms = print_.secondsSinceAsked * 1000;
}

bool TracedStyle::ready(const Frame& frame) {
    const bool moved = changed(frame);
    if (rested_) {
        // The picture from before is shown again if it is of this very view. An old one would look like a jump back.
        if (moved || moments_.size() > 1) there_ = false;
        rested_ = false;
        if (!moved && !(there_ && clean_)) {
            ask(frame);
            if (there_) moments_.pop_front();  // the one on screen is of the new moment as well, as nothing has changed
        }
    }
    if (moved) {
        // Things begin to move, or the size is another: the big picture that may be on its way would only keep the first preview waiting.
        if (frame.seconds - askedAt_ > kStill || frame.width != printOf_.width || frame.height != printOf_.height) sending_ = false;
        ask(frame);
    }
    fetch();

    progress_.trouble = job_->trouble();
    if (!progress_.trouble.empty()) there_ = false;
    // Another window than it was asked for shows the middle of it, as high as the window. It must not be too narrow for that.
    const bool fits = there_ && static_cast<double>(frame.width) * moments_.front().height <= static_cast<double>(frame.height) * moments_.front().width;
    const bool moving = moments_.size() > 1 || (preview_ && frame.seconds - askedAt_ < kStill);
    using State = Progress::State;
    progress_.state = !progress_.trouble.empty() ? State::Failed : !fits ? State::Waiting : moving ? State::Moving
                      : clean_ ? State::Done : State::Refining;
    progress_.moment = fits ? moments_.front().number : 0;
    progress_.width = fits ? shown_.width : 0;
    progress_.stuck = progress_.state == State::Refining && !sending_ && job_->stuck();
    return fits;
}

void TracedStyle::render(const Frame& frame) {
    const Moment& moment = moments_.front();
    glBindFramebuffer(GL_FRAMEBUFFER, frame.output);
    glViewport(0, 0, frame.width, frame.height);
    glDisable(GL_DEPTH_TEST);
    glUseProgram(pictureProgram_);
    glBindTexture(GL_TEXTURE_2D, shown_.name);
    setInteger(pictureProgram_, "uPicture", 0);
    glUniform2f(glGetUniformLocation(pictureProgram_, "uSize"), static_cast<float>(shown_.width), static_cast<float>(shown_.height));
    setNumber(pictureProgram_, "uPart", static_cast<double>(frame.width) / frame.height / (static_cast<double>(moment.width) / moment.height));
    glBindVertexArray(noVertices_);
    glDrawArrays(GL_TRIANGLES, 0, 3);
    for (const DrawItem& item : frame.items) {
        if (!isTraced(item)) drawBall(frame, item);
    }
}

// The marker, where it is now, but as the camera of the picture under it sees it. It is not hidden by the arm: one has to find it.
void TracedStyle::drawBall(const Frame& frame, const DrawItem& ball) {
    const Scene& scene = moments_.front().scene;
    const Camera camera = cameraOf(scene, frame.width, frame.height, 0.03, 30);
    const Vec3 centre = transformPoint(ball.model, {0, 0, 0}), toBall = centre - scene.eye;
    const double radius = frame.meshes[ball.mesh].shape.high.x, depth = dot(toBall, camera.forward);
    if (depth < 2 * radius) return;
    glUseProgram(ballProgram_);
    // A square around it, with room to spare for how the edges of a picture stretch things.
    const double middle[2] = {dot(toBall, camera.right) / (depth * camera.reachX), dot(toBall, camera.up) / (depth * camera.reachY)};
    const double reach = 1.6 * radius / depth;
    glUniform4f(glGetUniformLocation(ballProgram_, "uSquare"), static_cast<float>(middle[0]), static_cast<float>(middle[1]),
                static_cast<float>(reach / camera.reachX), static_cast<float>(reach / camera.reachY));
    setVector(ballProgram_, "uRight", camera.right * camera.reachX);
    setVector(ballProgram_, "uUp", camera.up * camera.reachY);
    setVector(ballProgram_, "uForward", camera.forward);
    setVector(ballProgram_, "uToBall", toBall);
    setNumber(ballProgram_, "uRadius", radius);
    setVector(ballProgram_, "uColor", ball.material.color);
    setVector(ballProgram_, "uTowardLight", normalize(studio::softboxes()[0].centre - centre));
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    glDrawArrays(GL_TRIANGLE_STRIP, 0, 4);
    glDisable(GL_BLEND);
}

const RegisterStyle registered({"traced", "Traced", -1, [] { return std::unique_ptr<Style>(new TracedStyle); }});

}
