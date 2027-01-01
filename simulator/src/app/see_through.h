#pragma once

#include <map>
#include <vector>

#include "../mesh_list.h"
#include "../scene.h"
#include "../styles/lens_pass.h"
#include "../ui.h"
#include "scene_items.h"

class SeeThrough {
public:
    enum class Looks { Fits, MayFit, DoesNotFit };

    void show(std::vector<Part> parts, Looks looks, const SceneItems& scene, const std::vector<double>& followerJoints, MeshList& meshes);
    void showBall(const DrawItem& marker);
    void showNothing() { items_.clear(); }
    void draw(const PixelRect& place, const SceneView& from, const std::vector<DrawItem>& scene, const MeshList& meshes);

private:
    struct Uploaded {
        unsigned int vertexArray = 0, buffer = 0;
        int vertexCount = 0;
        bool isInUse = false;
    };

    void drawSharp(const PixelRect& place, unsigned int framebuffer, const SceneView& from, const std::vector<DrawItem>& scene, const MeshList& meshes);
    void drawAll(const std::vector<DrawItem>& items, const MeshList& meshes);
    const Uploaded& uploaded(int meshIndex, const MeshList& meshes);
    void forgetUnused();

    SceneItems shown_;
    std::vector<DrawItem> items_;
    Color color_{};
    std::map<int, Uploaded> uploaded_;
    unsigned int program_ = 0;
    LensPass lensPass_;
};
