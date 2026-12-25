#pragma once

#include <string>
#include <vector>

enum class OnStop { Interrupt, LetFinish };

class ChildProcess {
public:
    ~ChildProcess();

    bool start(const std::vector<std::string>& command, std::string& error, OnStop onStop = OnStop::Interrupt);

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
    OnStop onStop_ = OnStop::Interrupt;
    std::string partial_, lastLine_;
    std::vector<std::string> lines_;
};
