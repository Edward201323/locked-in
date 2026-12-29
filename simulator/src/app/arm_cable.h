#pragma once

#include <optional>
#include <string>
#include <vector>

class ArmCable {
public:
    explicit ArmCable(std::vector<std::string> patterns) : patterns_(std::move(patterns)) {}

    bool isPluggedIn(double now);

private:
    std::vector<std::string> patterns_;
    std::optional<double> lookedAt_;
    bool isPluggedIn_ = false;
};
