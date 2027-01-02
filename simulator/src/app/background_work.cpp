#include "background_work.h"

#include <chrono>
#include <exception>
#include <new>
#include <utility>

void BackgroundWork::start(const std::string& whatItDoes, Work work) {
    whatItDoes_ = whatItDoes;
    cancelled_ = false;
    running_ = std::async(std::launch::async, std::move(work), std::cref(cancelled_));
}

std::string BackgroundWork::finishIfDone() {
    if (!isBusy() || running_.wait_for(std::chrono::seconds(0)) != std::future_status::ready) return "";
    try {
        const Finish finish = running_.get();
        finish();
    } catch (const std::bad_alloc&) {
        return "This needs more memory than there is.";
    } catch (const std::exception& problem) {
        return std::string("Something went wrong: ") + problem.what() + ".";
    }
    return "";
}
