#pragma once

#include <string>

class VideoWriter {
public:
    ~VideoWriter();

    bool start(const std::string& path, int width, int height, std::string& error);

    bool add(const unsigned char* bottomUpBgra, double seconds);

    bool finish(std::string& error);

    bool filming() const { return state_ != nullptr; }
    long frames() const { return frames_; }

private:
    struct State;
    State* state_ = nullptr;
    int width_ = 0, height_ = 0, sourceWidth_ = 0, sourceHeight_ = 0;
    long frames_ = 0;
    double lastSeconds_ = -1;
};
