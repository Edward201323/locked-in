#pragma once

#include <string>
#include <vector>

class ChildProcess {
public:
    ~ChildProcess();

    bool start(const std::vector<std::string>& command, std::string& error, bool finishesWhenInputCloses = false);

    void send(const std::string& text);

    void closeInput();

    void interrupt();

    void stop();

    bool pollRunning();

    int exitCode() const { return exitCode_; }
    const std::string& lastLine() const { return lastLine_; }

    std::vector<std::string> takeLines();

private:
    void readOutput();
    void endLine();
    void finish(int status);
    void closePipesAndForget();

    int pid_ = -1, output_ = -1, input_ = -1, exitCode_ = 0;
    bool finishesWhenInputCloses_ = false;
    std::string partial_, lastLine_;
    std::vector<std::string> lines_;
};
