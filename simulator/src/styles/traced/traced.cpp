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
#include "picture_texture.h"
#include "shaders.h"

namespace {

const double kMovementOfStillArmMetres = 0.0006;
const size_t kMaxMoments = 1000;
const double kStillAfterSeconds = 0.05;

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
    struct Moment {
        long number;
        Scene scene;
        int width, height;
    };
    enum class Shown { Nothing, Preview, Unfinished, Clean };

    pathtracer::Job& job(const Frame& frame);
    pathtracer::Job::Setup setupOf(const Frame& frame);
    bool differsFromLastRequest(const Frame& frame) const;
    bool itemsDifferFromLastRequest(const Frame& frame) const;
    void request(const Frame& frame);
    void showAgainAfterRest(const Frame& frame, bool changed);
    void fetchPicture();
    void takeNewestPicture();
    bool isWorseThanShown(const Moment& moment) const;
    void showUploadedPicture();
    bool fitsWindow(const Frame& frame) const;
    Progress::State stateOf(const Frame& frame, bool fits) const;
    void drawPicture(const Frame& frame) const;
    void drawBall(const Frame& frame, const DrawItem& ball) const;

    unsigned int pictureProgram_ = 0;
    unsigned int ballProgram_ = 0;
    unsigned int emptyVertexArray_ = 0;
    PictureTexture shownTexture_;
    PictureTexture uploadTexture_;

    std::deque<Moment> shownAndRequestedMoments_;
    std::vector<DrawItem> lastRequestedItems_;
    double lastRequestSeconds_ = 0;
    Shown shown_ = Shown::Nothing;
    bool rested_ = false;
    Progress progress_;

    bool uploading_ = false;
    pathtracer::Job::Print uploadedPrint_;
    Moment uploadedMoment_{};

    pathtracer::StudioSet studioSet_;
    std::unique_ptr<pathtracer::Job> job_;  // last member: its thread uses the ones above until it is destroyed
};

bool isInTracedPicture(const DrawItem& item) { return item.role != Role::Marker; }

void copyTracedItems(const Frame& frame, std::vector<DrawItem>& items) {
    items.clear();
    std::copy_if(frame.items.begin(), frame.items.end(), std::back_inserter(items), isInTracedPicture);
}

bool isSame(Vec3 a, Vec3 b) { return a.x == b.x && a.y == b.y && a.z == b.z; }

bool isSameView(const Scene& a, const Scene& b) {
    return isSame(a.eye, b.eye) && isSame(a.target, b.target) && a.verticalFov == b.verticalFov &&
           a.tableGrid == b.tableGrid;
}

bool hasMoved(const DrawItem& item, const DrawItem& before, const Mesh& mesh) {
    if (std::equal(item.model.m, item.model.m + 16, before.model.m)) return false;
    for (const double x : {mesh.low.x, mesh.high.x}) {
        for (const double y : {mesh.low.y, mesh.high.y}) {
            for (const double z : {mesh.low.z, mesh.high.z}) {
                const Vec3 corner{x, y, z};
                const Vec3 movement = transformPoint(item.model, corner) - transformPoint(before.model, corner);
                if (length(movement) > kMovementOfStillArmMetres) return true;
            }
        }
    }
    return false;
}

bool TracedStyle::init(std::string& error) {
    pictureProgram_ = linkProgram(traced::kPictureVertex, traced::kPictureFragment, error);
    ballProgram_ = linkProgram(traced::kBallVertex, traced::kBallFragment, error);
    if (!pictureProgram_ || !ballProgram_) return false;
    glGenVertexArrays(1, &emptyVertexArray_);
    shownTexture_.create();
    uploadTexture_.create();
    return true;
}

pathtracer::Job& TracedStyle::job(const Frame& frame) {
    if (!job_) job_ = std::make_unique<pathtracer::Job>(frame.tracing);
    return *job_;
}

pathtracer::Job::Setup TracedStyle::setupOf(const Frame& frame) {
    std::vector<DrawItem> tracedItems;
    copyTracedItems(frame, tracedItems);
    return [this, &meshes = frame.meshes, items = std::move(tracedItems), grid = frame.scene.tableGrid] {
        return studioSet_.arrange(items, meshes, grid);
    };
}

void TracedStyle::getReady(const Frame& frame) { job(frame).getReady(setupOf(frame)); }

void TracedStyle::rest() {
    if (job_) job_->rest();
    rested_ = true;
    uploading_ = false;
    progress_.state = Progress::State::Waiting;
    progress_.moment = 0;
    progress_.width = 0;
    progress_.stuck = false;
}

bool TracedStyle::differsFromLastRequest(const Frame& frame) const {
    if (shownAndRequestedMoments_.empty()) return true;
    const Moment& last = shownAndRequestedMoments_.back();
    if (frame.width != last.width || frame.height != last.height) return true;
    return !isSameView(frame.scene, last.scene) || itemsDifferFromLastRequest(frame);
}

bool TracedStyle::itemsDifferFromLastRequest(const Frame& frame) const {
    size_t compared = 0;
    for (const DrawItem& item : frame.items) {
        if (!isInTracedPicture(item)) continue;
        if (compared == lastRequestedItems_.size()) return true;
        const DrawItem& before = lastRequestedItems_[compared];
        ++compared;
        if (item.mesh != before.mesh || item.role != before.role) return true;
        if (!isSame(item.material.color, before.material.color)) return true;
        if (hasMoved(item, before, frame.meshes[item.mesh].shape)) return true;
    }
    return compared != lastRequestedItems_.size();
}

void TracedStyle::request(const Frame& frame) {
    const Scene& scene = frame.scene;
    const pathtracer::View view =
        pathtracer::viewOf(scene.eye, scene.target, scene.verticalFov, frame.width, frame.height);
    progress_.asked = job(frame).ask(setupOf(frame), view);
    copyTracedItems(frame, lastRequestedItems_);
    lastRequestSeconds_ = frame.seconds;
    std::deque<Moment>& moments = shownAndRequestedMoments_;
    moments.push_back({progress_.asked, scene, frame.width, frame.height});
    const auto oldestNotShown = moments.begin() + 1;
    if (moments.size() > kMaxMoments) moments.erase(oldestNotShown);
}

bool TracedStyle::isWorseThanShown(const Moment& moment) const {
    const bool showsRefined = shown_ == Shown::Unfinished || shown_ == Shown::Clean;
    const bool isOfShownMoment = moment.number == shownAndRequestedMoments_.front().number;
    return showsRefined && isOfShownMoment && uploadedPrint_.samples < progress_.samples && !uploadedPrint_.clean;
}

void TracedStyle::takeNewestPicture() {
    if (!job_->take(uploadedPrint_)) return;
    const std::deque<Moment>& moments = shownAndRequestedMoments_;
    const auto moment = std::find_if(moments.begin(), moments.end(), [&](const Moment& candidate) {
        return candidate.number == uploadedPrint_.moment;
    });
    if (moment == moments.end() || isWorseThanShown(*moment)) return;
    uploadedMoment_ = *moment;
    uploading_ = true;
    uploadTexture_.startPicture(uploadedPrint_.width, uploadedPrint_.height, uploadedMoment_.width,
                                uploadedMoment_.height);
}

void TracedStyle::fetchPicture() {
    if (!uploading_) takeNewestPicture();
    if (!uploading_) return;
    uploadTexture_.uploadNextRows(uploadedPrint_.forScreen);
    if (uploadTexture_.isUploaded()) showUploadedPicture();
}

void TracedStyle::showUploadedPicture() {
    uploading_ = false;
    std::swap(shownTexture_, uploadTexture_);
    std::deque<Moment>& moments = shownAndRequestedMoments_;
    while (!moments.empty() && moments.front().number <= uploadedMoment_.number) moments.pop_front();
    moments.push_front(uploadedMoment_);
    if (uploadedPrint_.preview) {
        shown_ = Shown::Preview;
    } else {
        shown_ = uploadedPrint_.clean ? Shown::Clean : Shown::Unfinished;
    }
    progress_.samples = uploadedPrint_.samples;
    progress_.ms = uploadedPrint_.secondsSinceAsked * 1000;
}

void TracedStyle::showAgainAfterRest(const Frame& frame, bool changed) {
    rested_ = false;
    if (changed || shownAndRequestedMoments_.size() > 1) shown_ = Shown::Nothing;
    if (changed || shown_ == Shown::Clean) return;
    request(frame);
    if (shown_ != Shown::Nothing) shownAndRequestedMoments_.pop_front();
}

bool TracedStyle::fitsWindow(const Frame& frame) const {
    if (shown_ == Shown::Nothing) return false;
    const Moment& moment = shownAndRequestedMoments_.front();
    return static_cast<double>(frame.width) * moment.height <= static_cast<double>(frame.height) * moment.width;
}

Progress::State TracedStyle::stateOf(const Frame& frame, bool fits) const {
    if (!progress_.trouble.empty()) return Progress::State::Failed;
    if (!fits) return Progress::State::Waiting;
    const bool requestedLately = frame.seconds - lastRequestSeconds_ < kStillAfterSeconds;
    if (shownAndRequestedMoments_.size() > 1) return Progress::State::Moving;
    if (shown_ == Shown::Preview && requestedLately) return Progress::State::Moving;
    return shown_ == Shown::Clean ? Progress::State::Done : Progress::State::Refining;
}

bool TracedStyle::ready(const Frame& frame) {
    const bool changed = differsFromLastRequest(frame);
    if (rested_) showAgainAfterRest(frame, changed);
    if (changed) {
        const bool startsMoving = frame.seconds - lastRequestSeconds_ > kStillAfterSeconds;
        const bool sizeChanged = frame.width != uploadedMoment_.width || frame.height != uploadedMoment_.height;
        if (startsMoving || sizeChanged) uploading_ = false;
        request(frame);
    }
    fetchPicture();

    progress_.trouble = job_->trouble();
    if (!progress_.trouble.empty()) shown_ = Shown::Nothing;
    const bool fits = fitsWindow(frame);
    progress_.state = stateOf(frame, fits);
    progress_.moment = fits ? shownAndRequestedMoments_.front().number : 0;
    progress_.width = fits ? shownTexture_.width() : 0;
    progress_.stuck = progress_.state == Progress::State::Refining && !uploading_ && job_->stuck();
    return fits;
}

void TracedStyle::render(const Frame& frame) {
    glBindFramebuffer(GL_FRAMEBUFFER, frame.output);
    glViewport(0, 0, frame.width, frame.height);
    glDisable(GL_DEPTH_TEST);
    glBindVertexArray(emptyVertexArray_);
    drawPicture(frame);
    for (const DrawItem& item : frame.items) {
        if (!isInTracedPicture(item)) drawBall(frame, item);
    }
}

void TracedStyle::drawPicture(const Frame& frame) const {
    const Moment& moment = shownAndRequestedMoments_.front();
    const double windowAspect = static_cast<double>(frame.width) / frame.height;
    const double pictureAspect = static_cast<double>(moment.width) / moment.height;
    glUseProgram(pictureProgram_);
    glBindTexture(GL_TEXTURE_2D, shownTexture_.name());
    setInteger(pictureProgram_, "uTextureWithTopRowFirst", 0);
    glUniform2f(glGetUniformLocation(pictureProgram_, "uPictureSizePixels"), static_cast<float>(shownTexture_.width()),
                static_cast<float>(shownTexture_.height()));
    setNumber(pictureProgram_, "uVisibleShareOfWidth", windowAspect / pictureAspect);
    glDrawArrays(GL_TRIANGLES, 0, 3);
}

void TracedStyle::drawBall(const Frame& frame, const DrawItem& ball) const {
    const Scene& scene = shownAndRequestedMoments_.front().scene;
    const Camera camera = cameraOf(scene, frame.width, frame.height, 0.03, 30);
    const Vec3 centre = transformPoint(ball.model, {0, 0, 0});
    const Vec3 toBall = centre - scene.eye;
    const double radius = frame.meshes[ball.mesh].shape.high.x;
    const double depth = dot(toBall, camera.forward);
    if (depth < 2 * radius) return;
    const double kRoomForPerspectiveStretch = 1.6;
    const double halfSize = kRoomForPerspectiveStretch * radius / depth;
    const double centreX = dot(toBall, camera.right) / (depth * camera.reachX);
    const double centreY = dot(toBall, camera.up) / (depth * camera.reachY);
    glUseProgram(ballProgram_);
    glUniform2f(glGetUniformLocation(ballProgram_, "uSquareCentre"), static_cast<float>(centreX),
                static_cast<float>(centreY));
    glUniform2f(glGetUniformLocation(ballProgram_, "uSquareHalfSize"), static_cast<float>(halfSize / camera.reachX),
                static_cast<float>(halfSize / camera.reachY));
    setVector(ballProgram_, "uRightToEdge", camera.right * camera.reachX);
    setVector(ballProgram_, "uUpToEdge", camera.up * camera.reachY);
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
