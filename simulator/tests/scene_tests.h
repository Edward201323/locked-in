#pragma once

#include <memory>
#include <string>

struct RobotModel;

// The table and the parts around the arm: where they are, the files they come from and the scenes they are saved in.
void testScenes(const std::string& folder);

// The arm as the program loads it.
std::shared_ptr<const RobotModel> robotOfTheProgram();
