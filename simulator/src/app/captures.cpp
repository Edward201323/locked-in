#include "captures.h"

#include <algorithm>
#include <cstdio>
#include <ctime>
#include <iterator>
#include <system_error>
#include <utility>

#include <GLFW/glfw3.h>

#include "../png.h"
#include "lens_pictures.h"
#include "menu.h"
#include "recording_list.h"

namespace {

const double kFrameMayComeEarlySeconds = 0.002;
const double kPictureToastSeconds = 3;

std::filesystem::path newStampedPath(const std::filesystem::path& folder, const std::string& extension,
                                     std::time_t at) {
    std::error_code ignored;
    std::filesystem::create_directories(folder, ignored);
    std::tm local{};
    localtime_r(&at, &local);
    char stamp[40];
    std::strftime(stamp, sizeof stamp, "so101-%Y%m%d-%H%M%S", &local);
    std::filesystem::path path = folder / (stamp + extension);
    for (int copy = 2; std::filesystem::exists(path); ++copy) {
        path = folder / (std::string(stamp) + "-" + std::to_string(copy) + extension);
    }
    return path;
}

double fNumberOf(Lens lens) { return lens == Lens::F4 ? 4 : 8; }

std::string throughLens(double fNumber) { return " with f/" + std::to_string(static_cast<int>(fNumber)); }

}

Captures::Captures(const Options& options)
    : screenshotsDir_(options.screenshotsDir),
      videosDir_(options.videosDir),
      lensPictures_(std::make_unique<LensPictures>(options.traceSettings)) {
    if (options.screenshotsDir.empty()) screenshotsDir_ = projectDir(options) / "screenshots";
    if (options.videosDir.empty()) videosDir_ = screenshotsDir_.parent_path() / "videos";
}

Captures::~Captures() = default;

std::optional<std::filesystem::path> Captures::writePicture(const std::vector<unsigned char>& rgb, int width, int height,
                                                            std::time_t takenAt, Toast& toast) {
    const std::filesystem::path path = newStampedPath(screenshotsDir_, ".png", takenAt);
    if (!writePng(path.string(), width, height, rgb)) {
        std::fprintf(stderr, "Could not save %s\n", path.string().c_str());
        toast.text = "Could not save the picture";
        return std::nullopt;
    }
    toast.text = "Saved screenshots/" + path.filename().string();
    return path;
}

void Captures::savePicture(Renderer& renderer, const PixelRect& place, double frameStart, Toast& toast) {
    pictureRequest = PictureRequest::None;
    toast.until = frameStart + kPictureToastSeconds;
    const auto path = writePicture(renderer.readTopDownRgb(place), place.width, place.height, std::time(nullptr), toast);
    if (path) std::printf("Saved %s\n", path->string().c_str());
}

void Captures::drawPictureThroughLens(const SceneControls& controls, const SceneView& scene, const std::vector<DrawItem>& items,
                                      int width, int height, double frameStart, Toast& toast) {
    pictureRequest = PictureRequest::None;
    LensPicture picture{fNumberOf(lens), std::time(nullptr), width, height, scene, {}, grippersToFocusOn(controls)};
    std::copy_if(items.begin(), items.end(), std::back_inserter(picture.items),
                 [](const DrawItem& item) { return item.role != Role::Marker; });
    toast = {"Drawing the picture" + throughLens(picture.fNumber) + "...", frameStart + kToastSeconds};
    lensPictures_->draw(std::move(picture), controls.renderer.meshes());
}

size_t Captures::picturesBeingDrawn() const { return lensPictures_->beingDrawn(); }

void Captures::saveDrawnPictures(double frameStart, Toast& toast) {
    const std::optional<DrawnLensPicture> drawn = lensPictures_->takeDrawn();
    if (!drawn) return;
    toast.until = frameStart + kPictureToastSeconds;
    const std::string through = throughLens(drawn->asked.fNumber);
    if (!drawn->trouble.empty()) {
        std::fprintf(stderr, "Could not draw a picture%s: %s\n", through.c_str(), drawn->trouble.c_str());
        toast.text = "Could not draw the picture" + through;
        return;
    }
    const auto path = writePicture(drawn->rgb, drawn->asked.width, drawn->asked.height, drawn->asked.clickedAt, toast);
    if (!path) return;
    std::printf("Saved %s%s, in focus at %.4f m, drawn in %.2f s\n", path->string().c_str(), through.c_str(),
                drawn->depthInFocusMetres, drawn->seconds);
}

void Captures::updateVideo(Renderer& renderer, int width, int height, double frameStart, Toast& toast) {
    if (videoToggleRequested) {
        videoToggleRequested = false;
        if (video.filming()) {
            stopVideo("", toast);
        } else {
            startVideo(width, height, toast);
        }
    }
    if (!video.filming()) return;
    if (width != videoWidth_ || height != videoHeight_) {
        stopVideo(": the window changed size", toast);
        return;
    }
    const bool frameDue = frameStart - lastVideoFrameAt_ >= 1 / kVideoFramesPerSecond - kFrameMayComeEarlySeconds;
    if (!frameDue) return;
    renderer.readBottomUpBgra(width, height, videoPixels_);
    video.add(videoPixels_.data(), frameStart - videoStartedAt);
    lastVideoFrameAt_ = frameStart;
}

void Captures::startVideo(int width, int height, Toast& toast) {
    videoPath_ = newStampedPath(videosDir_, ".mp4", std::time(nullptr));
    std::string error;
    if (!video.start(videoPath_.string(), width, height, error)) {
        std::fprintf(stderr, "Could not record a video: %s\n", error.c_str());
        toast = {"Could not record a video", glfwGetTime() + kToastSeconds};
        return;
    }
    videoWidth_ = width;
    videoHeight_ = height;
    videoStartedAt = glfwGetTime();
    lastVideoFrameAt_ = -1;
    std::printf("Recording a video of the window to %s\n", videoPath_.string().c_str());
}

void Captures::stopVideo(const std::string& messageSuffix, Toast& toast) {
    const double seconds = glfwGetTime() - videoStartedAt;
    const long frames = video.frames();
    std::string error;
    if (video.finish(error)) {
        std::printf("Saved %s (%.1f s, %ld pictures)%s\n", videoPath_.string().c_str(), seconds, frames,
                    messageSuffix.c_str());
        toast.text = "Saved videos/" + videoPath_.filename().string() + " (" + minutesAndSeconds(seconds) + ")";
    } else {
        std::fprintf(stderr, "Could not save %s: %s\n", videoPath_.string().c_str(), error.c_str());
        toast.text = "Could not save the video";
    }
    toast.until = glfwGetTime() + kToastSeconds;
}

bool Captures::beginFilm(const std::string& name, int width, int height, Toast& toast) {
    std::error_code ignored;
    std::filesystem::create_directories(videosDir_, ignored);
    filmPath_ = videosDir_ / (name + ".mp4");
    for (int copy = 2; std::filesystem::exists(filmPath_); ++copy) filmPath_ = videosDir_ / (name + "-" + std::to_string(copy) + ".mp4");
    filmWidth_ = width;
    filmHeight_ = height;
    std::string error;
    if (film_.start(filmPath_.string(), width, height, error)) return true;
    std::fprintf(stderr, "Could not save a video: %s\n", error.c_str());
    toast = {"Could not save a video", glfwGetTime() + kToastSeconds};
    return false;
}

FilmTook Captures::addToFilm(Renderer& renderer, int width, int height, double seconds) {
    if (width != filmWidth_ || height != filmHeight_) return FilmTook::NothingAsSizeChanged;
    renderer.readBottomUpBgra(width, height, videoPixels_);
    return film_.add(videoPixels_.data(), seconds) ? FilmTook::It : FilmTook::NothingYet;
}

void Captures::endFilm(const std::string& whyEarly, Toast& toast) {
    if (!film_.filming()) return;
    const double seconds = (film_.frames() - 1) / kVideoFramesPerSecond;
    const long frames = film_.frames();
    std::string error;
    if (film_.finish(error)) {
        std::printf("Saved %s (%.2f s, %ld pictures)\n", filmPath_.string().c_str(), seconds, frames);
        toast.text = "Saved videos/" + filmPath_.filename().string() + (whyEarly.empty() ? "" : ", but not to its end: " + whyEarly);
    } else {
        std::fprintf(stderr, "Could not save %s: %s\n", filmPath_.string().c_str(), error.c_str());
        toast.text = "Could not save the video";
    }
    toast.until = glfwGetTime() + kToastSeconds;
}
