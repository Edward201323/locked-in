#include "captures.h"

#include <cstdio>
#include <ctime>
#include <system_error>

#include <GLFW/glfw3.h>

#include "../png.h"
#include "recording_list.h"

namespace {

const double kFrameMayComeEarlySeconds = 0.002;
const double kPictureToastSeconds = 3;

std::filesystem::path newStampedPath(const std::filesystem::path& folder, const std::string& extension) {
    std::error_code ignored;
    std::filesystem::create_directories(folder, ignored);
    const std::time_t now = std::time(nullptr);
    std::tm local{};
    localtime_r(&now, &local);
    char stamp[40];
    std::strftime(stamp, sizeof stamp, "so101-%Y%m%d-%H%M%S", &local);
    std::filesystem::path path = folder / (stamp + extension);
    for (int copy = 2; std::filesystem::exists(path); ++copy) {
        path = folder / (std::string(stamp) + "-" + std::to_string(copy) + extension);
    }
    return path;
}

}

Captures::Captures(const Options& options) : screenshotsDir_(options.screenshotsDir), videosDir_(options.videosDir) {
    if (options.screenshotsDir.empty()) screenshotsDir_ = projectDir(options) / "screenshots";
    if (options.videosDir.empty()) videosDir_ = screenshotsDir_.parent_path() / "videos";
}

void Captures::savePicture(Renderer& renderer, int width, int height, double frameStart, Toast& toast) {
    pictureRequest = PictureRequest::None;
    toast.until = frameStart + kPictureToastSeconds;
    const std::filesystem::path path = newStampedPath(screenshotsDir_, ".png");
    if (!writePng(path.string(), width, height, renderer.readTopDownRgb(width, height))) {
        std::fprintf(stderr, "Could not save %s\n", path.string().c_str());
        toast.text = "Could not save the picture";
        return;
    }
    std::printf("Saved %s\n", path.string().c_str());
    toast.text = "Saved screenshots/" + path.filename().string();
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
    videoPath_ = newStampedPath(videosDir_, ".mp4");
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
