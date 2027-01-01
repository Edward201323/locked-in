#include "pathtracer/automatic_exposure.h"
#include "pathtracer/metal_exposure.h"
#include "pathtracer/metal_preview.h"

namespace pathtracer {

const char* const kWhyUnavailable = "there is no Metal on Windows";

struct MetalExposure::Implementation {};
bool MetalExposure::available(std::string* why) {
    if (why) *why = kWhyUnavailable;
    return false;
}
void MetalExposure::loadShapes(const World&) {}
void MetalExposure::releaseMemory() {}
std::vector<MetalExposure::RayHit> MetalExposure::intersect(const World&, const std::vector<Ray>&) { return {}; }
MetalExposure::MetalExposure(std::shared_ptr<const World>, const View&, const Settings&) {}
MetalExposure::~MetalExposure() = default;
void MetalExposure::setMaxExposeMilliseconds(double) {}
bool MetalExposure::expose(int, const std::atomic<bool>*) { return false; }
bool MetalExposure::done() const { return false; }
Picture MetalExposure::picture() const { return {}; }
std::vector<unsigned char> MetalExposure::developedRgb() { return {}; }
bool MetalExposure::developBgra(std::vector<unsigned char>&) { return false; }
double MetalExposure::samplesPerPixel() const { return 0; }
std::string MetalExposure::failure() const { return kWhyUnavailable; }
float MetalExposure::worstNoiseOutOf255() const { return 0; }
long long MetalExposure::nonFiniteSamples() const { return 0; }
MetalExposure::Times MetalExposure::times() const { return {}; }

struct MetalPreview::Implementation {
    AutomaticExposure exposure;
    std::string failure = kWhyUnavailable;
};
MetalPreview::MetalPreview() : implementation_(std::make_unique<Implementation>()) {}
MetalPreview::~MetalPreview() = default;
bool MetalPreview::render(const std::shared_ptr<const World>&, const View&, const Settings&, double, PreviewKind, const std::atomic<bool>*) {
    return false;
}
const std::string& MetalPreview::failure() const { return implementation_->failure; }
void MetalPreview::releaseMemory() {}
int MetalPreview::width() const { return 0; }
int MetalPreview::height() const { return 0; }
double MetalPreview::tracedSamples() const { return 0; }
View MetalPreview::asLastExposed(View view) const {
    if (!isAutomatic(view.automatic)) return view;
    view.sensor.exposure = implementation_->exposure.times();
    view.automatic = {};
    return view;
}
bool MetalPreview::exposureStillChanges() const { return implementation_->exposure.stillChanges(); }
const unsigned char* MetalPreview::bgra() const { return nullptr; }

}
