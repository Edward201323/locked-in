#include "process.h"

#include <cerrno>
#include <chrono>
#include <csignal>
#include <cstring>
#include <thread>

#include <fcntl.h>
#include <spawn.h>
#include <sys/wait.h>
#include <unistd.h>

extern char** environ;

namespace {

std::vector<char*> argumentsFor(const std::vector<std::string>& command) {
    std::vector<char*> arguments;
    for (const std::string& part : command) arguments.push_back(const_cast<char*>(part.c_str()));
    arguments.push_back(nullptr);
    return arguments;
}

std::vector<char*> environmentWithUnbufferedPython() {
    static char unbuffered[] = "PYTHONUNBUFFERED=1";
    std::vector<char*> environment;
    for (char** variable = environ; *variable; ++variable) environment.push_back(*variable);
    environment.push_back(unbuffered);
    environment.push_back(nullptr);
    return environment;
}

struct Pipe {
    int readEnd;
    int writeEnd;
};

bool makePipe(Pipe& made) {
    int ends[2];
    if (pipe(ends) != 0) return false;
    made = {ends[0], ends[1]};
    return true;
}

int spawn(const std::vector<std::string>& command, const Pipe& input, const Pipe& output, int& pid) {
    posix_spawn_file_actions_t actions;
    posix_spawn_file_actions_init(&actions);
    posix_spawn_file_actions_adddup2(&actions, input.readEnd, STDIN_FILENO);
    posix_spawn_file_actions_adddup2(&actions, output.writeEnd, STDOUT_FILENO);
    posix_spawn_file_actions_adddup2(&actions, output.writeEnd, STDERR_FILENO);
    for (int end : {output.readEnd, output.writeEnd, input.readEnd, input.writeEnd}) {
        posix_spawn_file_actions_addclose(&actions, end);
    }

    sigset_t interruptOnly;
    sigemptyset(&interruptOnly);
    sigaddset(&interruptOnly, SIGINT);
    posix_spawnattr_t attributes;
    posix_spawnattr_init(&attributes);
    posix_spawnattr_setsigdefault(&attributes, &interruptOnly);
    posix_spawnattr_setflags(&attributes, POSIX_SPAWN_SETSIGDEF);

    const int failure = posix_spawn(&pid, command[0].c_str(), &actions, &attributes, argumentsFor(command).data(),
                                    environmentWithUnbufferedPython().data());
    posix_spawnattr_destroy(&attributes);
    posix_spawn_file_actions_destroy(&actions);
    return failure;
}

}

ChildProcess::~ChildProcess() {
    stop();
}

bool ChildProcess::start(const std::vector<std::string>& command, std::string& error, bool finishesWhenInputCloses) {
    stop();
    lastLine_.clear();
    partial_.clear();
    lines_.clear();
    exitCode_ = 0;

    Pipe output, input;
    if (!makePipe(output) || !makePipe(input)) {
        error = std::string("cannot create a pipe: ") + std::strerror(errno);
        return false;
    }
    int pid = -1;
    const int failure = spawn(command, input, output, pid);
    close(output.writeEnd);
    close(input.readEnd);
    if (failure) {
        close(output.readEnd);
        close(input.writeEnd);
        error = "cannot start " + command[0] + ": " + std::strerror(failure);
        return false;
    }
    pid_ = pid;
    output_ = output.readEnd;
    input_ = input.writeEnd;
    finishesWhenInputCloses_ = finishesWhenInputCloses;
    for (int end : {output_, input_}) {
        fcntl(end, F_SETFL, O_NONBLOCK);
        fcntl(end, F_SETFD, FD_CLOEXEC);
    }
    return true;
}

void ChildProcess::send(const std::string& text) {
    if (input_ >= 0 && write(input_, text.data(), text.size()) < 0 && errno == EPIPE) closeInput();
}

void ChildProcess::closeInput() {
    if (input_ >= 0) close(input_);
    input_ = -1;
}

void ChildProcess::interrupt() {
    if (pid_ >= 0) kill(pid_, SIGINT);
}

std::vector<std::string> ChildProcess::takeLines() {
    std::vector<std::string> lines;
    lines.swap(lines_);
    return lines;
}

void ChildProcess::closePipesAndForget() {
    closeInput();
    if (output_ >= 0) close(output_);
    output_ = -1;
    pid_ = -1;
    finishesWhenInputCloses_ = false;
}

void ChildProcess::endLine() {
    if (partial_.empty()) return;
    lastLine_ = partial_;
    lines_.push_back(partial_);
    partial_.clear();
}

void ChildProcess::readOutput() {
    char buffer[1024];
    while (output_ >= 0) {
        const ssize_t size = read(output_, buffer, sizeof buffer);
        if (size <= 0) break;
        for (ssize_t i = 0; i < size; ++i) {
            if (buffer[i] == '\n' || buffer[i] == '\r') {
                endLine();
            } else {
                partial_ += buffer[i];
            }
        }
    }
}

void ChildProcess::finish(int status) {
    readOutput();
    endLine();
    closePipesAndForget();
    exitCode_ = WIFEXITED(status) ? WEXITSTATUS(status) : 128 + WTERMSIG(status);
}

bool ChildProcess::pollRunning() {
    if (pid_ < 0) return false;
    readOutput();
    int status = 0;
    if (waitpid(pid_, &status, WNOHANG) != pid_) return true;
    finish(status);
    return false;
}

void ChildProcess::stop() {
    if (pid_ < 0) return;
    if (finishesWhenInputCloses_) {
        closePipesAndForget();
        return;
    }
    int status = 0;
    kill(pid_, SIGINT);
    const int kTriesInTwoSeconds = 200;
    for (int tries = 0; tries < kTriesInTwoSeconds; ++tries) {
        if (waitpid(pid_, &status, WNOHANG) == pid_) {
            finish(status);
            return;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    kill(pid_, SIGKILL);
    waitpid(pid_, &status, 0);
    finish(status);
}
