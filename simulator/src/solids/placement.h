#pragma once

#include <functional>
#include <optional>
#include <vector>

#include "../scene_layout.h"
#include "part_bodies.h"

struct Rectangle {  // Seen from above.
    double lowX, highX, lowY, highY;

    bool overlaps(const Rectangle& other) const {
        return lowX < other.highX && other.lowX < highX && lowY < other.highY && other.lowY < highY;
    }
    Rectangle movedBy(double x, double y) const { return {lowX + x, highX + x, lowY + y, highY + y}; }
    Rectangle widenedBy(double margin) const {
        return {lowX - margin, highX + margin, lowY - margin, highY + margin};
    }
};

// Keeps the parts of a scene out of each other. Those that are inside each other already do not hold each other back, but
// they cannot be moved deeper into each other.
class Placement {
public:
    // What the arm's readings can be off by. It can seem to be so far in the table that it stands on.
    static constexpr double kArmMeasuringErrorMetres = 0.005;
    static constexpr double kDeepestAtRestMetres = 0.0005;
    static constexpr int kFloor = -1;  // In place of a part's id. The floor counts for robots, whose arm can reach under it.

    void setArmJoints(const std::vector<double>& joints) { bodies_.setArmJoints(joints); }

    struct Pair {
        int partId, otherId;
    };
    // The arm that follows the readings is only in a table or the floor if it is further in than they can be off.
    std::vector<Pair> insideEachOther(const SceneLayout& layout, double allowedMetres = 0);

    // The first part that is not the same in both layouts and would be inside another one, and which one that is.
    std::optional<Pair> hindrance(const SceneLayout& before, const SceneLayout& after);

    // How much of a level way a part can go. It slides along what it meets.
    Vec3 levelWay(const SceneLayout& layout, const Part& part, Vec3 way);
    struct StraightWay {
        Vec3 done;
        std::optional<int> stoppedBy;  // The id of a part.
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

    // The layout with one part changed, and with it what stands on that or lies in its drawer.
    SceneLayout withChanged(const SceneLayout& before, const Part& changed);
    // The parts that go up or down with the top of a part, as they stand on it, or on something that does.
    std::vector<int> carriedBy(const SceneLayout& layout, int partId, bool goesDown);
    bool hangsInTheAir(const SceneLayout& layout, const Part& part);

    // The part on the ground at the free place nearest to another, rather on a table than on the floor. Nothing if it does
    // not fit anywhere. One that opens gets the room for that too.
    struct Wishes {
        std::function<bool(double x, double y)> isGood;    // Elsewhere it only goes if no such place is free.
        std::function<double(double x, double y)> turnAt;  // Its turn about z at each place, in whole degrees.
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
    using StandsOnIt = std::function<bool(const Part& part)>;
    std::vector<int> carriedBy(const SceneLayout& layout, int partId, bool goesDown, const StandsOnIt& standsOnIt);
    void openAndTakeAlong(const Part& before, const SceneLayout& layoutBefore, SceneLayout& after);

    Rectangle roomFor(const Part& part);

    std::vector<const Part*> partsInTheWay(const SceneLayout& layout, const Part& part, bool alreadyInside);
    Vec3 slide(const Body& body, const std::vector<const Part*>& inTheWay, Vec3 way);
    bool isFree(const Body& body, const std::vector<const Part*>& others);

    PartBodies bodies_;
    std::vector<Checked> checked_;
    double allowedWhenChecked_ = 0;
    std::vector<Pair> found_;
};
