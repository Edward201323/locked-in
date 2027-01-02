#pragma once

#include <map>
#include <memory>

#include "drawing/pad_picture.h"
#include "physics/world.h"

class DrawnPads {
public:
    struct Body {
        int body = -1, firstPiece = -1;
    };
    void addPad(int part, Body pad) { pads_[part].of = pad; }
    void addPencil(int part, Body pencil) { pencils_[part] = pencil; }

    void noteTouches(const physics::World& world);
    const drawing::Drawing* drawingOn(int pad) const;
    void bringPicturesUpToDate();
    std::shared_ptr<const drawing::PadPicture> pictureOf(int pad) const;

private:
    struct Press {
        bool isDown = false;
        int stepsInAir = 0;
        double newtons = 0;
        Vec3 fromPoint;
    };
    struct Pad {
        Body of;
        std::unique_ptr<drawing::DrawnPad> drawn;
        std::shared_ptr<const drawing::PadPicture> picture;
        std::map<int, Press> pressOf = {};
    };
    std::map<int, Pad> pads_;
    std::map<int, Body> pencils_;
    double notedAtSeconds_ = -1;
};
