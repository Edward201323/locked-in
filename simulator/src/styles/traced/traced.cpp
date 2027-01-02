#include <algorithm>
#include <array>
#include <cmath>
#include <deque>
#include <iterator>
#include <memory>
#include <optional>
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

const double kNegligibleMovementMetres = 0.0006;
const size_t kMaxMoments = 1000;
const double kStandstillAfterSeconds = 0.05;

class EqualDelayAfterRequest {
public:
    void startOver() { lastDelays_.fill(0); }
    void addPicture(double secondsFromRequestUntilReady) {
        std::rotate(lastDelays_.begin(), lastDelays_.begin() + 1, lastDelays_.end());
        lastDelays_.back() = secondsFromRequestUntilReady;
    }
    bool isOver(double secondsSinceRequest) const {
        const double kLongestSeconds = 0.04;
        const double kFrameMayComeEarlySeconds = 0.002;
        std::array<double, kDelays> sorted = lastDelays_;
        std::sort(sorted.begin(), sorted.end());
        const double longestButOne = sorted[kDelays - 2];
        return secondsSinceRequest >= std::min(longestButOne, kLongestSeconds) - kFrameMayComeEarlySeconds;
    }

private:
    static constexpr size_t kDelays = 8;
    std::array<double, kDelays> lastDelays_{};
};

class TracedStyle : public Style {
public:
    bool init(std::string& error) override;
    const char* styleShownWhileWaiting() const override { return "studio"; }
    void prepareInBackground(const Frame& frame) override;
    void updatePicture(const Frame& frame) override;
    bool hasPictureFor(const Frame& frame) const override;
    void render(const Frame& frame) override;
    void pauseWhileHidden() override;
    const Progress* progress() const override { return &progress_; }

private:
    using Quality = pathtracer::Job::Quality;
    struct Moment {
        long number;
        SceneView scene;
        int width, height;
        double requestedSeconds;
        PixelRect place;
        PixelSize view;
    };
    struct ShownPicture {
        std::optional<Quality> quality;
        Moment moment{};
        double samplesPerPixel = 0;
        double millisecondsUntilShown = 0;
    };

    pathtracer::Job& job(const Frame& frame);
    pathtracer::Job::Setup setupOf(const Frame& frame);
    bool differsFromLastRequest(const Frame& frame) const;
    bool itemsDifferFromLastRequest(const Frame& frame) const;
    bool timeChangesPicture(const Frame& frame) const;
    bool hasNewerRequestThanShown() const { return requestedMoments_.back().number > shown_.moment.number; }
    void requestIfChanged(const Frame& frame);
    void waitForMovingPicture();
    void request(const Frame& frame);
    void dropUploadDelayingFirstPreview(const Frame& frame);
    void showAgainAfterPause(const Frame& frame, bool changed);
    void fetchPicture(const Frame& frame);
    void takeNewestPicture();
    bool isWorseThanShown(const Moment& moment) const;
    void showUploadedPicture();
    void markAsShown(const Moment& moment);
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
    bool exposureStillChanges_ = false;
    EqualDelayAfterRequest delayWhileMoving_;
    int requestsInARow_ = 0;
    bool hasWaitedForPicture_ = false;
    int requestsBeforeWaitingAgain_ = 0;
    pathtracer::Job::Print uploadedPrint_;
    Moment uploadedMoment_{};

    pathtracer::StudioSet studioSetOfJobsThread_;
    std::unique_ptr<pathtracer::Job> job_;  // Last member: its thread uses the ones above until it is destroyed
};

bool isInTracedPicture(const DrawItem& item) { return item.role != Role::Marker; }

void copyTracedItems(const Frame& frame, std::vector<DrawItem>& items) {
    items.clear();
    std::copy_if(frame.items.begin(), frame.items.end(), std::back_inserter(items), isInTracedPicture);
}

bool isSame(Vec3 a, Vec3 b) { return a.x == b.x && a.y == b.y && a.z == b.z; }

bool isSame(const Material& a, const Material& b) {
    return isSame(a.color, b.color) && a.roughness == b.roughness && a.metallic == b.metallic &&
           a.pattern == b.pattern && isSame(a.patternAlong, b.patternAlong) && a.grid.on == b.grid.on &&
           isSame(a.grid.crossing, b.grid.crossing) && isSame(a.grid.half, b.grid.half) && a.drawn == b.drawn;
}

bool isSame(const std::optional<Vec3>& a, const std::optional<Vec3>& b) {
    return a && b ? isSame(*a, *b) : a.has_value() == b.has_value();
}

bool isSameView(const SceneView& a, const SceneView& b) {
    return isSame(a.eye, b.eye) && isSame(a.target, b.target) && isSame(a.up, b.up) &&
           a.verticalFovRadians == b.verticalFovRadians && a.lightRigIndex == b.lightRigIndex &&
           isSame(a.lampAt, b.lampAt) && a.lens == b.lens && (!a.lens || a.cameraNumber == b.cameraNumber);
}

bool hasMoved(const DrawItem& item, const DrawItem& before, const Mesh& mesh) {
    if (std::equal(item.model.m, item.model.m + 16, before.model.m)) return false;
    for (const double x : {mesh.low.x, mesh.high.x}) {
        for (const double y : {mesh.low.y, mesh.high.y}) {
            for (const double z : {mesh.low.z, mesh.high.z}) {
                const Vec3 corner{x, y, z};
                const Vec3 movement = transformPoint(item.model, corner) - transformPoint(before.model, corner);
                if (length(movement) > kNegligibleMovementMetres) return true;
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
    return [this, &meshes = frame.meshes, items = std::move(tracedItems), lightRigIndex = frame.scene.lightRigIndex,
            lampAt = frame.scene.lampAt] {
        return studioSetOfJobsThread_.arrange(items, meshes, lightRigIndex, lampAt);
    };
}

void TracedStyle::prepareInBackground(const Frame& frame) { job(frame).loadShapesInBackground(setupOf(frame)); }

void TracedStyle::pauseWhileHidden() {
    if (job_) job_->pauseWhileHidden();
    wasPaused_ = true;
    uploading_ = false;
    progress_.state = Progress::State::Waiting;
    progress_.shownPictureNumber = 0;
    progress_.shownWidthPixels = 0;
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
        if (!isSame(item.material, before.material) || !isSame(item.paint, before.paint)) return true;
        if (hasMoved(item, before, frame.meshes[item.meshIndex])) return true;
    }
    return compared != lastRequestedItems_.size();
}

bool TracedStyle::timeChangesPicture(const Frame& frame) const {
    const SceneView& scene = frame.scene;
    if (!scene.lens || scene.cameraSeconds == requestedMoments_.back().scene.cameraSeconds) return false;
    return exposureStillChanges_ || (scene.timeShows && scene.lens->noise.electronsAtWhite > 0);
}

void TracedStyle::request(const Frame& frame) {
    const SceneView& scene = frame.scene;
    progress_.requestedPictureNumber =
        job(frame).requestPicture(setupOf(frame), pathtracer::viewOf(scene, frame.width, frame.height));
    copyTracedItems(frame, lastRequestedItems_);
    if (frame.seconds - lastRequestSeconds_ > kStandstillAfterSeconds) delayWhileMoving_.startOver();
    lastRequestSeconds_ = frame.seconds;
    requestedMoments_.push_back(
        {progress_.requestedPictureNumber, scene, frame.width, frame.height, frame.seconds, frame.place(), frame.view});
    if (requestedMoments_.size() > kMaxMoments) {
        const auto oldestNotShown = requestedMoments_.begin() + 1;
        requestedMoments_.erase(oldestNotShown);
    }
}

bool TracedStyle::isWorseThanShown(const Moment& moment) const {
    const bool showsRefined = shown_.quality == Quality::Unfinished || shown_.quality == Quality::Clean;
    const bool isOfShownMoment = moment.number == shown_.moment.number;
    return showsRefined && isOfShownMoment && uploadedPrint_.samplesPerPixel < shown_.samplesPerPixel &&
           uploadedPrint_.quality != Quality::Clean;
}

void TracedStyle::takeNewestPicture() {
    if (!job_->takeNewestPicture(uploadedPrint_)) return;
    exposureStillChanges_ = uploadedPrint_.exposureStillChanges;
    const auto isOfPrint = [&](const Moment& moment) { return moment.number == uploadedPrint_.requestNumber; };
    const auto moment = std::find_if(requestedMoments_.begin(), requestedMoments_.end(), isOfPrint);
    if (moment == requestedMoments_.end() || isWorseThanShown(*moment)) return;
    uploadedMoment_ = *moment;
    uploading_ = true;
    uploadTexture_.startPicture(uploadedPrint_.width, uploadedPrint_.height, uploadedMoment_.width,
                                uploadedMoment_.height);
}

void TracedStyle::waitForMovingPicture() {
    const int kRequestsUntilItIsAMovement = 3;
    const int kRequestsWithoutWaitingAfterALateOne = 8;
    const double kLongestWaitSeconds = 0.016;
    hasWaitedForPicture_ = false;
    if (requestsInARow_ < kRequestsUntilItIsAMovement) return;
    if (requestsBeforeWaitingAgain_ > 0) {
        --requestsBeforeWaitingAgain_;
        return;
    }
    const bool came = job_->waitForPicture(progress_.requestedPictureNumber, kLongestWaitSeconds);
    if (!came) requestsBeforeWaitingAgain_ = kRequestsWithoutWaitingAfterALateOne;
    if (came && uploading_ && uploadedPrint_.quality == Quality::Preview) uploading_ = false;
    hasWaitedForPicture_ = came;
}

void TracedStyle::fetchPicture(const Frame& frame) {
    if (!uploading_) takeNewestPicture();
    if (!uploading_) return;
    const bool isPreview = uploadedPrint_.quality == Quality::Preview;
    const double secondsSinceRequest = frame.seconds - uploadedMoment_.requestedSeconds;
    if (!uploadTexture_.isUploaded()) {
        uploadTexture_.uploadNextRows(uploadedPrint_.bgra);
        if (isPreview && uploadTexture_.isUploaded()) delayWhileMoving_.addPicture(secondsSinceRequest);
    }
    const bool mayBeShown = !isPreview || hasWaitedForPicture_ || delayWhileMoving_.isOver(secondsSinceRequest);
    if (uploadTexture_.isUploaded() && mayBeShown) showUploadedPicture();
}

void TracedStyle::showUploadedPicture() {
    uploading_ = false;
    std::swap(shownTexture_, uploadTexture_);
    shown_.quality = uploadedPrint_.quality;
    shown_.samplesPerPixel = uploadedPrint_.samplesPerPixel;
    shown_.millisecondsUntilShown = uploadedPrint_.secondsSinceRequest * 1000;
    markAsShown(uploadedMoment_);
}

void TracedStyle::markAsShown(const Moment& moment) {
    shown_.moment = moment;
    while (requestedMoments_.front().number < moment.number) requestedMoments_.pop_front();
}

void TracedStyle::showAgainAfterPause(const Frame& frame, bool changed) {
    wasPaused_ = false;
    if (changed || hasNewerRequestThanShown()) shown_.quality.reset();
    if (changed || shown_.quality == Quality::Clean) return;
    request(frame);
    if (shown_.quality) markAsShown(requestedMoments_.back());
}

bool TracedStyle::hasPictureFor(const Frame& frame) const {
    if (!shown_.quality) return false;
    const Moment& moment = shown_.moment;
    if (moment.scene.lens || frame.scene.lens) {
        const bool isOfSameView = moment.view.width == frame.view.width && moment.view.height == frame.view.height;
        return isOfSameView || moment.scene.lens == frame.scene.lens;
    }
    const bool isWideEnough =
        static_cast<double>(frame.width) * moment.height <= static_cast<double>(frame.height) * moment.width;
    return isWideEnough;
}

Progress::State TracedStyle::stateOf(const Frame& frame) const {
    if (!progress_.failureReason.empty()) return Progress::State::Failed;
    if (!hasPictureFor(frame)) return Progress::State::Waiting;
    if (hasNewerRequestThanShown()) return Progress::State::Moving;
    const bool requestedLately = frame.seconds - lastRequestSeconds_ < kStandstillAfterSeconds;
    if (shown_.quality == Quality::Preview && requestedLately) return Progress::State::Moving;
    if (shown_.quality == Quality::Clean) return Progress::State::Done;
    return !uploading_ && job_->refiningFailed() ? Progress::State::RefiningFailed : Progress::State::Refining;
}

void TracedStyle::updateProgress(const Frame& frame) {
    const bool showsPicture = hasPictureFor(frame);
    progress_.state = stateOf(frame);
    progress_.shownPictureNumber = showsPicture ? shown_.moment.number : 0;
    progress_.shownWidthPixels = showsPicture ? shownTexture_.width() : 0;
    const bool isThroughLensBefore = showsPicture && !(shown_.moment.scene.lens == frame.scene.lens);
    progress_.placeOfPictureBefore = isThroughLensBefore ? std::optional(shown_.moment.place) : std::nullopt;
    progress_.samplesPerPixel = shown_.samplesPerPixel;
    progress_.millisecondsUntilShown = shown_.millisecondsUntilShown;
}

void TracedStyle::requestIfChanged(const Frame& frame) {
    const bool changed = differsFromLastRequest(frame) || timeChangesPicture(frame);
    if (wasPaused_) showAgainAfterPause(frame, changed);
    if (!changed) return;
    dropUploadDelayingFirstPreview(frame);
    request(frame);
}

void TracedStyle::dropUploadDelayingFirstPreview(const Frame& frame) {
    const bool startsMoving = frame.seconds - lastRequestSeconds_ > kStandstillAfterSeconds;
    const bool sizeChanged = frame.width != uploadedMoment_.width || frame.height != uploadedMoment_.height;
    if (startsMoving || sizeChanged) uploading_ = false;
}

void TracedStyle::updatePicture(const Frame& frame) {
    const double lastRequestSeconds = lastRequestSeconds_;
    const long lastRequested = progress_.requestedPictureNumber;
    requestIfChanged(frame);
    const bool requestedNow = progress_.requestedPictureNumber != lastRequested;
    requestsInARow_ = requestedNow && frame.seconds - lastRequestSeconds < kStandstillAfterSeconds ? requestsInARow_ + 1 : 0;
    waitForMovingPicture();
    fetchPicture(frame);
    progress_.failureReason = job_->failureReason();
    if (!progress_.failureReason.empty()) shown_.quality.reset();
    updateProgress(frame);
    progress_.isDrawnWhenPictureCame = hasWaitedForPicture_;
}

void TracedStyle::render(const Frame& frame) {
    glBindFramebuffer(GL_FRAMEBUFFER, kWindowFramebuffer);
    const std::optional<CameraLens>& lens = shown_.moment.scene.lens;
    const PixelRect place = lens == frame.scene.lens ? frame.place() : shown_.moment.place;
    if (lens) glClear(GL_COLOR_BUFFER_BIT);
    glViewport(place.left, place.bottom, place.width, place.height);
    glDisable(GL_DEPTH_TEST);
    glBindVertexArray(emptyVertexArray_);
    drawPicture(frame);
    if (lens) return;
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
    const bool fillsItsPlace = moment.scene.lens || frame.scene.lens;
    setNumber(pictureProgram_, "uVisibleShareOfWidth", fillsItsPlace ? 1 : windowAspect / pictureAspect);
    glDrawArrays(GL_TRIANGLES, 0, 3);
}

void TracedStyle::drawBall(const Frame& frame, const DrawItem& ball) const {
    const SceneView& scene = shown_.moment.scene;
    const double kNearMetres = 0.03;
    const double kFarMetres = 30;
    const Camera camera = cameraOf(scene, frame.width, frame.height, kNearMetres, kFarMetres);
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
    const studio::LightRig rig = studio::lightRigWithLampAt(scene.lightRigIndex, scene.lampAt);
    setVector(ballProgram_, "uTowardLight", normalize(rig.softboxes[0].centre - centre));
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    glDrawArrays(GL_TRIANGLE_STRIP, 0, 4);
    glDisable(GL_BLEND);
}

const RegisterStyle registered({"traced", "Traced", -1, [] { return std::unique_ptr<Style>(new TracedStyle); }});

}
