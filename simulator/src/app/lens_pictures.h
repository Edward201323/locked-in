#pragma once

#include <ctime>
#include <deque>
#include <optional>
#include <string>
#include <vector>

#include "../mesh_list.h"
#include "../pathtracer/engine.h"
#include "../pathtracer/studio_set.h"
#include "../scene.h"
#include "background_work.h"

struct SceneControls;

struct LensPicture {
    double fNumber;
    std::time_t clickedAt;
    int width, height;
    SceneView scene;
    std::vector<DrawItem> items;
    std::vector<Vec3> wantedInFocus;
};

struct DrawnLensPicture {
    LensPicture asked;
    std::vector<unsigned char> rgb;
    double depthInFocusMetres = 0, seconds = 0;
    std::string trouble;
};

class LensPictures {
public:
    explicit LensPictures(const pathtracer::Settings& settings) : settings_(settings) {}

    void draw(LensPicture picture, const MeshList& meshes);
    std::optional<DrawnLensPicture> takeDrawn();
    size_t beingDrawn() const { return waiting_.size() + work_.isBusy(); }

private:
    void startNext();

    const pathtracer::Settings settings_;
    const MeshList* meshes_ = nullptr;
    pathtracer::StudioSet studioSetOfWork_;
    std::deque<LensPicture> waiting_;
    std::optional<DrawnLensPicture> drawn_;
    BackgroundWork work_;  // Stays last: it waits for the work, which uses the members above.
};

std::vector<Vec3> grippersToFocusOn(const SceneControls& controls);
std::string whyPictureStaysSharp(const SceneControls& controls);
