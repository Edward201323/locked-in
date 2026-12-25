#pragma once

#include <atomic>
#include <memory>
#include <string>

#include "engine.h"

namespace pathtracer {

class MetalPreview {
public:
    MetalPreview();
    ~MetalPreview();

    bool take(const std::shared_ptr<const World>& world, const View& view, const Settings& settings, double budgetMs,
              bool hurry, const std::atomic<bool>* stop);
    const std::string& failure() const;
    void releaseMemory();

    int width() const;
    int height() const;
    double tracedSamples() const;
    const unsigned char* forScreen() const;

private:
    struct Implementation;
    std::unique_ptr<Implementation> implementation_;
};

}
