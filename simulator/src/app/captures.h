#pragma once

#include <ctime>
#include <filesystem>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "../renderer.h"
#include "../video.h"
#include "options.h"

constexpr double kToastSeconds = 4;

class LensPictures;
struct SceneControls;

struct Toast {
    std::string text;
    double until = 0;
};

enum class Lens { Sharp, F8, F4 };
enum class PictureRequest { None, ViewOnly, WholeWindow };
enum class FilmTook { It, NothingYet, NothingAsSizeChanged };

inline constexpr double kVideoFramesPerSecond = 60;

class Captures {
public:
    explicit Captures(const Options& options);
    ~Captures();

    void savePicture(Renderer& renderer, const PixelRect& place, double frameStart, Toast& toast);
    void drawPictureThroughLens(const SceneControls& controls, const SceneView& scene, const std::vector<DrawItem>& items,
                                int width, int height, double frameStart, Toast& toast);
    void saveDrawnPictures(double frameStart, Toast& toast);
    size_t picturesBeingDrawn() const;

    void updateVideo(Renderer& renderer, int width, int height, double frameStart, Toast& toast);
    void stopVideo(const std::string& messageSuffix, Toast& toast);

    bool beginFilm(const std::string& name, int width, int height, Toast& toast);
    FilmTook addToFilm(Renderer& renderer, int width, int height, double seconds);
    void endFilm(const std::string& whyEarly, Toast& toast);

    bool takesWholeWindow() const {
        return video.filming() || videoToggleRequested || pictureRequest == PictureRequest::WholeWindow;
    }

    PictureRequest pictureRequest = PictureRequest::None;
    Lens lens = Lens::Sharp;
    bool videoToggleRequested = false;
    VideoWriter video;
    double videoStartedAt = 0;

private:
    void startVideo(int width, int height, Toast& toast);
    std::optional<std::filesystem::path> writePicture(const std::vector<unsigned char>& rgb, int width, int height,
                                                      std::time_t takenAt, Toast& toast);

    std::filesystem::path screenshotsDir_;
    std::filesystem::path videosDir_;
    std::filesystem::path videoPath_;
    std::filesystem::path filmPath_;
    VideoWriter film_;
    int filmWidth_ = 0;
    int filmHeight_ = 0;
    double lastVideoFrameAt_ = 0;
    int videoWidth_ = 0;
    int videoHeight_ = 0;
    std::vector<unsigned char> videoPixels_;
    std::unique_ptr<LensPictures> lensPictures_;
};
