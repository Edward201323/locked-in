#pragma once

#include <string>

#include "pose.h"

struct Sample {
    long long seq = 0;
    double sentAtUnixSeconds = 0;
    Pose measured{};
    long long session = 0;
};

class UdpReceiver {
public:
    ~UdpReceiver();

    bool open(int port, std::string& error);

    int drain(Sample& latest);

    long long received = 0;
    long long lost = 0;
    long long malformed = 0;

private:
    int socket_ = -1;
    long long expectedSeq_ = -1;
};
