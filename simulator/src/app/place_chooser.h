#pragma once

#include <future>
#include <optional>
#include <string>
#include <vector>

#include "arm_collision.h"
#include "scene_physics.h"

struct ChosenPlace {
    Part thing;
    bool isFree = false;
    bool isChecked = false;
    std::string whyNot;
    double besideMetres = 0;
};

class PlaceChooser {
public:
    enum class Ended { No, LostHold, Slipped, Moved, CantHere, Goes };

    explicit PlaceChooser(ScenePhysics& physics) : physics_(physics) {}

    bool isOn() const { return choosing_.has_value(); }
    bool isOf(int arm) const { return isOn() && choosing_->arm == arm; }
    std::vector<int> armAndThing() const { return isOn() ? std::vector<int>{choosing_->arm, choosing_->thing} : std::vector<int>{}; }
    void begin(int arm, int thing);
    void end() { choosing_.reset(); }
    void turn();
    bool pointAt(const std::optional<Vec3>& inRoom);
    Ended follow(const SceneLayout& layout, const ArmCollision& collision, double now);
    void takeThere(const SceneLayout& layout);
    void takeRightHere();
    const std::string& whyNotRightHere() const { return whyNotRightHere_; }

    std::optional<PlaceWish> wish() const;
    const std::optional<ChosenPlace>& place() const { return choosing_ ? choosing_->place : kNowhere; }

private:
    struct Surroundings {
        std::vector<Vec3> parts;
        std::vector<double> joints;
    };
    struct Choosing {
        int arm = 0, thing = 0;
        physics::Pose inHand;
        Mat4 inRoom;
        std::optional<double> heading;
        int turnsToMake = 0;
        std::optional<double> turnsFrom;
        std::optional<Vec3> mouseAt, pointedAt, lookedAt, shownAt;
        GrabPlace seen;
        std::optional<ChosenPlace> place;
        Surroundings allAround;
        double restsSince = 0;
        bool isClicked = false, isCheckedAgain = false, isRightHere = false;
        std::optional<GrabPlace> rightHere;
    };
    static inline const std::optional<ChosenPlace> kNowhere;

    std::optional<Mat4> whereIs(int part) const;
    Surroundings surroundings() const;
    bool hasSomethingMoved() const;
    bool wasMovedInRoom() const;
    bool pointsElsewhere() const;
    void look(const SceneLayout& layout);
    std::optional<GrabPlace> lookQuickly() const;
    void show(const SceneLayout& layout, const GrabPlace& seen, bool isChecked);
    void startCheck(std::function<GrabPlace()> check);
    Ended putRightHere(const ArmCollision& collision);
    void readCheck(const SceneLayout& layout);
    bool goThereIfChecked();

    ScenePhysics& physics_;
    std::optional<Choosing> choosing_;
    std::string whyNotRightHere_;
    long looks_ = 0, lookChecked_ = 0;
    std::future<GrabPlace> check_;
};
