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
    const char* styleShownWhileWaiting() const override { return "studio"; }
    void prepareInBackground(const Frame& frame) override;
    bool hasPictureFor(const Frame& frame) override;
    void render(const Frame& frame) override;
    void pauseWhileHidden() override;
    const Progress* progress() const override { return &progress_; }

private:
    struct Moment {
        long number;
        SceneView scene;
        int width, height;
    };
    struct ShownPicture {
        enum class Quality { None, Preview, Unfinished, Clean };
        Quality quality = Quality::None;
        Moment moment{};
        double samplesPerPixel = 0;
        double millisecondsUntilShown = 0;
    };

    pathtracer::Job& job(const Frame& frame);
    pathtracer::Job::Setup setupOf(const Frame& frame);
    bool differsFromLastRequest(const Frame& frame) const;
    bool itemsDifferFromLastRequest(const Frame& frame) const;
    bool hasNewerRequestThanShown() const { return requestedMoments_.back().number > shown_.moment.number; }
    void requestIfChanged(const Frame& frame);
    void request(const Frame& frame);
    void showAgainAfterPause(const Frame& frame, bool changed);
    void fetchPicture();
    void takeNewestPicture();
    bool isWorseThanShown(const Moment& moment) const;
    void showUploadedPicture();
    bool showsPictureWideEnoughFor(const Frame& frame) const;
    Progress::State stateOf(const Frame& frame) const;
    void updateProgress(const Frame& frame);
    void drawPicture(const Frame& frame) const;
    void drawBall(const Frame& frame, const DrawItem& ball) const;

    unsigned int pictureProgram_ = 0;
    unsigned int ballProgram_ = 0;
    unsigned int emptyVertexArray_ = 0;
    PictureTexture shownTexture_;
    PictureTexture uploadTexture_;

    std::deque<Moment> requestedMoments_;
    std::vector<DrawItem> lastRequestedItems_;
    double lastRequestSeconds_ = 0;
    ShownPicture shown_;
    bool wasPaused_ = false;
    Progress progress_;

    bool uploading_ = false;
    pathtracer::Job::Print uploadedPrint_;
    Moment uploadedMoment_{};

    pathtracer::StudioSet studioSetOfJobsThread_;
    std::unique_ptr<pathtracer::Job> job_;  // last member: its thread uses the ones above until it is destroyed
};

bool isInTracedPicture(const DrawItem& item) { return item.role != Role::Marker; }

void copyTracedItems(const Frame& frame, std::vector<DrawItem>& items) {
    items.clear();
    std::copy_if(frame.items.begin(), frame.items.end(), std::back_inserter(items), isInTracedPicture);
}

bool isSame(Vec3 a, Vec3 b) { return a.x == b.x && a.y == b.y && a.z == b.z; }

bool isSameView(const SceneView& a, const SceneView& b) {
    return isSame(a.eye, b.eye) && isSame(a.target, b.target) && a.verticalFovRadians == b.verticalFovRadians &&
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
        return studioSetOfJobsThread_.arrange(items, meshes, grid);
    };
}

void TracedStyle::prepareInBackground(const Frame& frame) { job(frame).prepareInBackground(setupOf(frame)); }

void TracedStyle::pauseWhileHidden() {
    if (job_) job_->pauseWhileHidden();
    wasPaused_ = true;
    uploading_ = false;
    progress_.state = Progress::State::Waiting;
    progress_.shownPictureNumber = 0;
    progress_.shownWidthPixels = 0;
    progress_.stuck = false;
}

bool TracedStyle::differsFromLastRequest(const Frame& frame) const {
    if (requestedMoments_.empty()) return true;
    const Moment& last = requestedMoments_.back();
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
        if (item.meshIndex != before.meshIndex || item.role != before.role) return true;
        if (!isSame(item.material.color, before.material.color)) return true;
        if (hasMoved(item, before, frame.meshes[item.meshIndex])) return true;
    }
    return compared != lastRequestedItems_.size();
}

void TracedStyle::request(const Frame& frame) {
    const SceneView& scene = frame.scene;
    const pathtracer::View view =
        pathtracer::viewOf(scene.eye, scene.target, scene.verticalFovRadians, frame.width, frame.height);
    progress_.requestedPictureNumber = job(frame).requestPicture(setupOf(frame), view);
    copyTracedItems(frame, lastRequestedItems_);
    lastRequestSeconds_ = frame.seconds;
    requestedMoments_.push_back({progress_.requestedPictureNumber, scene, frame.width, frame.height});
    if (requestedMoments_.size() > kMaxMoments) requestedMoments_.erase(requestedMoments_.begin() + 1);
}

bool TracedStyle::isWorseThanShown(const Moment& moment) const {
    using Quality = ShownPicture::Quality;
    const bool showsRefined = shown_.quality == Quality::Unfinished || shown_.quality == Quality::Clean;
    const bool isOfShownMoment = moment.number == shown_.moment.number;
    return showsRefined && isOfShownMoment && uploadedPrint_.samplesPerPixel < shown_.samplesPerPixel &&
           !uploadedPrint_.clean;
}

void TracedStyle::takeNewestPicture() {
    if (!job_->takeNewestPicture(uploadedPrint_)) return;
    const auto isOfPrint = [&](const Moment& moment) { return moment.number == uploadedPrint_.requestNumber; };
    const auto moment = std::find_if(requestedMoments_.begin(), requestedMoments_.end(), isOfPrint);
    if (moment == requestedMoments_.end() || isWorseThanShown(*moment)) return;
    uploadedMoment_ = *moment;
    uploading_ = true;
    uploadTexture_.startPicture(uploadedPrint_.width, uploadedPrint_.height, uploadedMoment_.width,
                                uploadedMoment_.height);
}

void TracedStyle::fetchPicture() {
    if (!uploading_) takeNewestPicture();
    if (!uploading_) return;
    uploadTexture_.uploadNextRows(uploadedPrint_.bgra);
    if (uploadTexture_.isUploaded()) showUploadedPicture();
}

void TracedStyle::showUploadedPicture() {
    uploading_ = false;
    std::swap(shownTexture_, uploadTexture_);
    if (uploadedPrint_.preview) {
        shown_.quality = ShownPicture::Quality::Preview;
    } else {
        shown_.quality = uploadedPrint_.clean ? ShownPicture::Quality::Clean : ShownPicture::Quality::Unfinished;
    }
    shown_.moment = uploadedMoment_;
    shown_.samplesPerPixel = uploadedPrint_.samplesPerPixel;
    shown_.millisecondsUntilShown = uploadedPrint_.secondsSinceRequest * 1000;
    while (requestedMoments_.front().number < shown_.moment.number) requestedMoments_.pop_front();
}

void TracedStyle::showAgainAfterPause(const Frame& frame, bool changed) {
    using Quality = ShownPicture::Quality;
    wasPaused_ = false;
    if (changed || hasNewerRequestThanShown()) shown_.quality = Quality::None;
    if (changed || shown_.quality == Quality::Clean) return;
    request(frame);
    if (shown_.quality == Quality::None) return;
    shown_.moment = requestedMoments_.back();
    requestedMoments_.pop_front();
}

bool TracedStyle::showsPictureWideEnoughFor(const Frame& frame) const {
    if (shown_.quality == ShownPicture::Quality::None) return false;
    const Moment& moment = shown_.moment;
    return static_cast<double>(frame.width) * moment.height <= static_cast<double>(frame.height) * moment.width;
}

Progress::State TracedStyle::stateOf(const Frame& frame) const {
    using Quality = ShownPicture::Quality;
    if (!progress_.failureReason.empty()) return Progress::State::Failed;
    if (!showsPictureWideEnoughFor(frame)) return Progress::State::Waiting;
    if (hasNewerRequestThanShown()) return Progress::State::Moving;
    const bool requestedLately = frame.seconds - lastRequestSeconds_ < kStillAfterSeconds;
    if (shown_.quality == Quality::Preview && requestedLately) return Progress::State::Moving;
    return shown_.quality == Quality::Clean ? Progress::State::Done : Progress::State::Refining;
}

void TracedStyle::updateProgress(const Frame& frame) {
    const bool showsPicture = showsPictureWideEnoughFor(frame);
    progress_.state = stateOf(frame);
    progress_.shownPictureNumber = showsPicture ? shown_.moment.number : 0;
    progress_.shownWidthPixels = showsPicture ? shownTexture_.width() : 0;
    progress_.samplesPerPixel = shown_.samplesPerPixel;
    progress_.millisecondsUntilShown = shown_.millisecondsUntilShown;
    progress_.stuck = progress_.state == Progress::State::Refining && !uploading_ && job_->refiningFailed();
}

void TracedStyle::requestIfChanged(const Frame& frame) {
    const bool changed = differsFromLastRequest(frame);
    if (wasPaused_) showAgainAfterPause(frame, changed);
    if (!changed) return;
    const bool startsMoving = frame.seconds - lastRequestSeconds_ > kStillAfterSeconds;
    const bool sizeChanged = frame.width != uploadedMoment_.width || frame.height != uploadedMoment_.height;
    if (startsMoving || sizeChanged) uploading_ = false;
    request(frame);
}

bool TracedStyle::hasPictureFor(const Frame& frame) {
    requestIfChanged(frame);
    fetchPicture();
    progress_.failureReason = job_->failureReason();
    if (!progress_.failureReason.empty()) shown_.quality = ShownPicture::Quality::None;
    updateProgress(frame);
    return showsPictureWideEnoughFor(frame);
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
    const Moment& moment = shown_.moment;
    const double windowAspect = static_cast<double>(frame.width) / frame.height;
    const double pictureAspect = static_cast<double>(moment.width) / moment.height;
    glUseProgram(pictureProgram_);
    glBindTexture(GL_TEXTURE_2D, shownTexture_.name());
    setInteger(pictureProgram_, "uTextureWithTopRowFirst", 0);
    setPair(pictureProgram_, "uPictureSizePixels", shownTexture_.width(), shownTexture_.height());
    setNumber(pictureProgram_, "uVisibleShareOfWidth", windowAspect / pictureAspect);
    glDrawArrays(GL_TRIANGLES, 0, 3);
}

void TracedStyle::drawBall(const Frame& frame, const DrawItem& ball) const {
    const SceneView& scene = shown_.moment.scene;
    const Camera camera = cameraOf(scene, frame.width, frame.height, 0.03, 30);
    const Vec3 centre = transformPoint(ball.model, {0, 0, 0});
    const Vec3 toBall = centre - scene.eye;
    const double radius = frame.meshes[ball.meshIndex].high.x;
    const double depth = dot(toBall, camera.forward);
    if (depth < 2 * radius) return;
    const double kRoomForPerspectiveStretch = 1.6;
    const double halfSize = kRoomForPerspectiveStretch * radius / depth;
    const double centreX = dot(toBall, camera.right) / (depth * camera.tanHalfWidth);
    const double centreY = dot(toBall, camera.up) / (depth * camera.tanHalfHeight);
    glUseProgram(ballProgram_);
    setPair(ballProgram_, "uSquareCentre", centreX, centreY);
    setPair(ballProgram_, "uSquareHalfSize", halfSize / camera.tanHalfWidth, halfSize / camera.tanHalfHeight);
    setVector(ballProgram_, "uRightToEdge", camera.right * camera.tanHalfWidth);
    setVector(ballProgram_, "uUpToEdge", camera.up * camera.tanHalfHeight);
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
