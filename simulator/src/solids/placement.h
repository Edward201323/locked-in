#pragma once

#include <functional>
#include <optional>
#include <vector>

#include "../scene_layout.h"
#include "part_bodies.h"

struct AreaSeenFromAbove {
    double lowX, highX, lowY, highY;

    bool overlaps(const AreaSeenFromAbove& other) const {
        return lowX < other.highX && other.lowX < highX && lowY < other.highY && other.lowY < highY;
    }
    AreaSeenFromAbove movedBy(double x, double y) const { return {lowX + x, highX + x, lowY + y, highY + y}; }
    AreaSeenFromAbove widenedBy(double margin) const {
        return {lowX - margin, highX + margin, lowY - margin, highY + margin};
    }
};

class Placement {
public:
    static constexpr double kArmMeasuringErrorMetres = 0.005;
    static constexpr double kDeepestAtRestMetres = 0.0005;
    static constexpr int kFloor = -1;

    void setArmJoints(const std::vector<double>& joints) { bodies_.setArmJoints(joints); }

    struct Pair {
        int partId, otherId;
    };
    std::vector<Pair> insideEachOther(const SceneLayout& layout, double allowedMetres = 0);

    std::optional<Pair> hindrance(const SceneLayout& before, const SceneLayout& after);

    Vec3 levelWay(const SceneLayout& layout, const Part& part, Vec3 way);
    struct StraightWay {
        Vec3 done;
        std::optional<int> stoppedBy;
    };
    StraightWay straightWay(const SceneLayout& layout, const Part& part, Vec3 way);

    static constexpr double kLowMetres = 0.05;
    struct Drag {
        double upAtStart;
        bool climbs;
    };
    Drag beginDrag(const SceneLayout& layout, const Part& part);
    Part dragged(const SceneLayout& layout, const Part& part, Vec3 way, const Drag& drag);

    struct Landing {
        Part part;
        std::optional<int> inTheWay;
        std::optional<int> on;
    };
    Landing landing(const SceneLayout& layout, Part part);
    Landing landingInside(const SceneLayout& layout, const Part& part);

    SceneLayout withChanged(const SceneLayout& before, const Part& changed);
    std::vector<int> carriedBy(const SceneLayout& layout, int partId, bool goesDown);
    bool hangsInTheAir(const SceneLayout& layout, const Part& part);

    struct Wishes {
        std::function<bool(double x, double y)> isGood;
        std::function<double(double x, double y)> turnAt;
    };
    std::optional<Part> onFreePlace(const SceneLayout& layout, Part part, double nearX, double nearY, const Wishes& wishes);
    std::optional<Part> onFreePlace(const SceneLayout& layout, const Part& part, double nearX, double nearY) {
        return onFreePlace(layout, part, nearX, nearY, {});
    }

private:
    struct Checked {
        Part part;
        std::vector<double> armJoints;
    };
    struct Depth {
        double metres;
        Vec3 wayOut;
    };

    std::optional<Part> steppedTo(const SceneLayout& layout, const Part& part, double rise, Vec3 way, const Drag& drag);

    bool areInsideEachOther(const Part& a, const Part& b);
    bool isInFloor(const Part& part);
    bool isOnlyMeasuredInside(const Part& part, const Part& other);
    bool isDeeperInsideThan(double metres, const Part& part, const Part& other);
    bool goesDeeper(const Part& before, const Part& after, const Part& otherBefore, const Part& otherAfter);
    Depth depthOf(const Body& body, const Body& other) const;
    bool standsOn(const Part& part, const Part& other);
    bool standsOn(const Part& part, const Body& other);
    bool standsOnAnything(const SceneLayout& layout, const Part& part);
    double sinkingOfHangingBase(const SceneLayout& layout, const Part& before, const Part& after);
    using StandsOnIt = std::function<bool(const Part& part)>;
    std::vector<int> carriedBy(const SceneLayout& layout, int partId, bool goesDown, const StandsOnIt& standsOnIt);
    void openAndTakeAlong(const Part& before, const SceneLayout& layoutBefore, SceneLayout& after);

    AreaSeenFromAbove roomWithOpenings(const Part& part);
    struct TakenAreas {
        std::vector<AreaSeenFromAbove> levelTables, others;
    };
    TakenAreas areasTakenIn(const SceneLayout& layout);

    std::vector<const Part*> partsInTheWay(const SceneLayout& layout, const Part& part, bool alreadyInside);
    Vec3 slide(const Body& body, const std::vector<const Part*>& inTheWay, Vec3 way);
    bool isFree(const Body& body, const std::vector<const Part*>& others);

    PartBodies bodies_;
    std::vector<Checked> checked_;
    double allowedWhenChecked_ = 0;
    std::vector<Pair> found_;
};
