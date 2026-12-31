#pragma once

#include <optional>
#include <string>
#include <vector>

#include "scene_physics.h"

struct ChosenPlace {
    Part thing;
    bool isFree = false;
    bool isChecked = false;
    std::string whyNot;
};

class PlaceChooser {
public:
    enum class Ended { No, LostHold, Slipped, Moved };

    explicit PlaceChooser(ScenePhysics& physics) : physics_(physics) {}

    bool isOn() const { return choosing_.has_value(); }
    bool isFor(int arm, int thing) const { return isOn() && choosing_->arm == arm && choosing_->thing == thing; }
    std::vector<int> armAndThing() const { return isOn() ? std::vector<int>{choosing_->arm, choosing_->thing} : std::vector<int>{}; }
    void begin(int arm, int thing);
    void end() { choosing_.reset(); }
    void turn();
    void pointAt(const std::optional<Vec3>& inRoom);
    Ended follow(const SceneLayout& layout, double now);
    bool takeThere(const SceneLayout& layout);

    const std::optional<ChosenPlace>& place() const { return choosing_ ? choosing_->place : kNowhere; }

private:
    struct Choosing {
        int arm = 0, thing = 0;
        physics::Pose inHand;
        Vec3 inRoom;
        std::optional<int> quarterTurns;
        std::optional<Vec3> pointedAt, lookedAt;
        std::optional<ChosenPlace> place;
        std::vector<Vec3> whereAllWas;
        double restsSince = 0;
    };
    static inline const std::optional<ChosenPlace> kNowhere;

    std::optional<Vec3> whereIs(int part) const;
    std::vector<Vec3> whereAllIs() const;
    bool hasSomethingMoved() const;
    std::optional<PlaceWish> wish() const;
    void look(const SceneLayout& layout, bool isQuick);

    ScenePhysics& physics_;
    std::optional<Choosing> choosing_;
};
