#pragma once

#include <optional>
#include <vector>

#include "../scene_layout.h"
#include "scene_items.h"
#include "view_camera.h"

struct ViewOfScene {
    const ViewCamera& camera;
    ViewSize size;
    const SceneItems& items;
    const std::vector<Mat4>& linkPosesInRoom;
    const MeshList& meshes;
};

struct BoxAround {
    Mat4 roomFromBox;
    Vec3 low, high;

    Vec3 corner(int i) const;
};

BoxAround boxAround(const Part& part, const ViewOfScene& view);

Ray rayThrough(double x, double y, const ViewCamera& camera, ViewSize view);

std::optional<double> nearestAlong(Vec3 from, Vec3 direction, const Ray& ray);
