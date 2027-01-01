#pragma once

#include <atomic>
#include <memory>
#include <string>

#include "engine.h"

namespace pathtracer {

constexpr double kFirstGuessOfMsPerPixel = 6e-6;

enum class PreviewKind { WhileMoving, StandingStill };

class MetalPreview {
public:
    MetalPreview();
    ~MetalPreview();

    bool render(const std::shared_ptr<const World>& world, const View& view, const Settings& settings, double budgetMs,
                PreviewKind kind, const std::atomic<bool>* stop);
    const std::string& failure() const;
    void releaseMemory();

    int width() const;
    int height() const;
    double tracedSamples() const;
    View asLastExposed(View view) const;
    bool exposureStillChanges() const;
    const unsigned char* bgra() const;

private:
    struct Implementation;
    std::unique_ptr<Implementation> implementation_;
};

}
