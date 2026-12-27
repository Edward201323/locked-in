#pragma once

#include <limits>
#include <optional>
#include <vector>

#include "motor.h"
#include "rigid.h"

namespace physics {

// A hinge, with the body that hangs on it.
struct Hinge {
    int body = 0;
    int above = -1;   // The hinge on which its other body hangs, or -1 if that stands still.
    Pose inAbove;     // Where it is in that body, or in the room. It turns about its z.
    Pose bodyInside;  // Where the body is in it.
    double mass = 0;
    Vec3 inertia;  // Of the body, about its axes.
    double lowest = 0, highest = 0;
    std::optional<Motor> motor;
    Goal goal;
    bool isOnPath = false;  // It turns as its goal does, whatever is in the way, and past its end stops.

    double angle = 0, speed = 0;
    double angleBefore = 0;  // One step ago.
    int atMostDrive = 0;   // 1 or -1 while the motor does all it can.
    double stopped = 0;    // Newton metre seconds from the end stops in one part of a step.
    double drive = 0, motorTorque = 0;
};

struct Twist {
    Vec3 velocity, spin;
};

// All bodies that hang on hinges, while a step is worked out. What is solved for is how fast each hinge turns, not how each
// body moves. So no hinge can open, and a push on one body moves all others at once as it must.
class Linkage {
public:
    Linkage(std::vector<Hinge>& hinges, std::vector<int> awake, Vec3 gravity, double partSeconds);

    int count() const { return static_cast<int>(awake_.size()); }
    int bodyOf(int link) const { return hinge(link).body; }

    // One part of a step: begin, push as much as in the part before, settle, push until all is right, move, settle, push
    // again, end.
    void begin();
    bool settle();  // Which motors do all they can. True if others than before: then a push has another effect.
    void push(int link, Vec3 newtonSeconds, Vec3 turning);  // At its centre of mass, and about it.
    void stopAtEnds();
    void move(bool isPushed);
    void end(bool wasBlow);

    Twist twist(int link) const { return twistFor(link, speeds_); }
    Pose pose(int link) const { return next_.poses[link]; }  // Now. The pushes of a part act on it where it was before `move`.

    // What a push would do.
    std::vector<double> speedsGained(int link, Vec3 newtonSeconds, Vec3 turning) const;
    Twist twistFor(int link, const std::vector<double>& speeds) const;

private:
    struct Places {
        std::vector<Pose> poses;
        std::vector<Vec3> axes, points;  // Of the hinges.
        std::vector<Vec3> levers;        // How fast body i moves for the speed of hinge k, at i * count + k.
    };
    // Square and symmetric.
    struct Matrix {
        int size = 0;
        std::vector<double> cells;
        double& at(int row, int column) { return cells[row * size + column]; }
        double at(int row, int column) const { return cells[row * size + column]; }
    };
    Hinge& hinge(int link) { return hinges_[awake_[link]]; }
    const Hinge& hinge(int link) const { return hinges_[awake_[link]]; }
    void place(const std::vector<double>& angles, Places& places) const;
    Matrix inertiaAt(const Places& places) const;
    std::vector<double> torquesAgainst(const Places& places, const std::vector<double>& speeds) const;
    std::vector<double> accelerations(const Places& places, const std::vector<double>& speeds) const;
    Matrix inverseOf(const Matrix& matrix) const;
    double wantedDrive(int link) const;

    std::vector<Hinge>& hinges_;
    std::vector<int> awake_, above_;  // The link above each, or -1.
    Vec3 gravity_;
    double seconds_;

    Places now_, next_;  // Pushes act on the bodies where they were when the part began.
    std::vector<double> angles_, anglesBefore_, speeds_, speedsBefore_, stoppedBefore_;
    std::vector<double> momentum_, pushed_;
    Matrix inertia_, gains_;  // The speed gained for each newton metre second, with what the motors do about it.
    bool hasGains_ = false, hasMoved_ = false;
};

}
