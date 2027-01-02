#pragma once

#include <cstdint>
#include <map>
#include <memory>
#include <optional>
#include <vector>

#include "drawing/grain.h"
#include "drawing/pencil_tip.h"

namespace drawing {

struct Touch {
    double xMm = 0, yMm = 0, newtons = 0;

    bool operator==(const Touch& other) const { return xMm == other.xMm && yMm == other.yMm && newtons == other.newtons; }
};

struct Stroke {
    int tool = 0;
    std::vector<Touch> touches;

    bool operator==(const Stroke& other) const { return tool == other.tool && touches == other.touches; }
};

struct CellArea {
    int left = 0, top = 0, right = 0, bottom = 0;

    bool isEmpty() const { return left >= right || top >= bottom; }
    void add(const CellArea& other);
};

struct Picture {
    int cellsPerPixel = 1, width = 0, height = 0;
    std::vector<uint8_t> grey;
};

class Drawing {
public:
    explicit Drawing(std::shared_ptr<const Grain> grain);

    void touch(int tool, Touch touch);
    void lift(int tool);
    void clear();
    void drawAgain(std::vector<Stroke> strokes);

    const std::vector<Stroke>& strokes() const { return strokes_; }
    Picture picture(int cellsPerPixel) const;
    CellArea takeChanged();
    void update(Picture& picture, const CellArea& changed) const;

private:
    struct Place {
        double xMm = 0, yMm = 0;
        int smearedColumns = 0, smearedRows = 0;
    };
    struct OnPad {
        size_t stroke = 0;
        double toNextMarkMm = 0;
        Place marked;
        double hardestNewtons = 0;
    };
    struct Pencil {
        PencilTip tip;
        std::optional<OnPad> onPad;
    };

    void markBetween(Pencil& pencil, const Touch& from, const Touch& to);
    void pressHarder(Pencil& pencil, double newtons);
    void addGraphite(const PencilTip& tip, const TipContact& contact, const Place& place, const CellArea& under, std::vector<int>& added);

    std::shared_ptr<const Grain> grain_;
    std::vector<Stroke> strokes_;
    std::map<int, Pencil> pencils_;
    std::vector<uint16_t> graphite_;
    std::vector<int> added_, addedBefore_;
    std::vector<float> pressed_;
    CellArea changed_;
};

}
