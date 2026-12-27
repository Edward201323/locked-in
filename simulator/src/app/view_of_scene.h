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
    const std::vector<Mat4>& linkPoses;  // In the room.
    const MeshList& meshes;
};

struct BoxAround {
    Mat4 roomFromBox;
    Vec3 low, high;

    Vec3 corner(int i) const;
};

// Along the part's own axes. A robot's holds all of the arm as it stands, and that of a part that opens all that is open.
BoxAround boxAround(const Part& part, const ViewOfScene& view);

Ray rayThrough(double x, double y, const ViewCamera& camera, ViewSize view);

// How far along a line the ray comes nearest to it. Nothing if one looks along the line, or if that is behind the eye.
std::optional<double> nearestAlong(Vec3 from, Vec3 direction, const Ray& ray);
