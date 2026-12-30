#pragma once

#include <string>
#include <vector>

#include "physics/sight.h"
#include "physics/world.h"

enum class Hold { Holds, NearlySlides, Slides };

struct BodyOwner {
    enum class Kind { Robot, Loose, Still };
    int partId = 0;
    Kind kind = Kind::Still;
};

struct PartTouch {
    int presser = 0, pressed = 0;
    Vec3 at;
    double pressNewtons = 0;
    Vec3 pushNewtons;
    double nearSliding = 0;
    Hold hold = Hold::Holds;
    bool isBehind = false;
};

std::vector<PartTouch> touchesOf(const physics::World& world, const std::vector<BodyOwner>& ownerOfBody, const physics::Sight& sight);

struct Presser {
    int partId = 0;
    double newtons = 0;
    Hold hold = Hold::Holds;
};
std::vector<Presser> pressersOf(int partId, const std::vector<PartTouch>& touches);

const char* wordsFor(Hold hold);
std::string newtonWords(double newtons);
