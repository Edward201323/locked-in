#pragma once

#include <memory>
#include <string>

struct RobotModel;

void testScenes(const std::string& folder);

std::shared_ptr<const RobotModel> robotOfTheProgram();
