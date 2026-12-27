#pragma once

#include <string>
#include <vector>

#include "physics/sight.h"
#include "physics/world.h"

// How well friction holds two things that press on each other.
enum class Hold { Holds, NearlySlides, Slides };

// The part that a body of the physics belongs to. The floor is still and has the id 0.
struct BodyOwner {
    enum class Kind { Robot, Loose, Still };
    int partId = 0;
    Kind kind = Kind::Still;
};

// Where a body of one part presses on a body of another, or of the same one, as the fingers of a gripper that is shut. However many
// points that takes, it is one touch, unless they push in ways that are clearly not the same.
struct PartTouch {
    // Two things push each other alike, but one says that a robot presses what it holds, a thing the table that it lies on, and the
    // upper one of two things the lower one.
    int presser = 0, pressed = 0;  // The ids of the parts.
    Vec3 at;                       // The middle of the push: there a single one would do the same.
    double pressNewtons = 0;       // Along the normal.
    Vec3 pushNewtons;              // On what is pressed, with the friction.
    // The share that the two parts need of the friction they could have, from 0 to 1, at all the places where they touch. A block slides
    // out of a gripper only if it does so at both fingers, and those may strain against each other for as long as they like.
    double nearSliding = 0;
    Hold hold = Hold::Holds;
    bool isBehind = false;         // Something else is between it and the eye.
};

std::vector<PartTouch> touchesOf(const physics::World& world, const std::vector<BodyOwner>& ownerOfBody, const physics::Sight& sight);

// What one part is pressed by, the hardest first.
struct Presser {
    int partId = 0;
    double newtons = 0;
    Hold hold = Hold::Holds;  // The worst of their touches.
};
std::vector<Presser> pressersOf(int partId, const std::vector<PartTouch>& touches);

const char* wordsFor(Hold hold);
std::string newtonWords(double newtons);
