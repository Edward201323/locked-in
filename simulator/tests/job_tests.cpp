// The window's traced pictures: what Job hands out, of which moment, and what it must not hand out any more.

#include "job_tests.h"
#include "pathtracer_testing.h"
#include "pathtracer/metal_exposure.h"

namespace {

View standard(int width = 1280, int height = 800) { return viewOf({0.1, -0.9, 0.45}, {0, 0, 0.09}, 0.6, width, height); }

void pause(double seconds) { std::this_thread::sleep_for(std::chrono::duration<double>(std::max(seconds, 0.0))); }

// The next print for which `wanted` is true, waited for at most `patience` seconds.
template <class Wanted>
bool wait(Job& job, Job::Print& print, Wanted wanted, double patience = 5) {
    for (const double until = seconds() + patience; seconds() < until; pause(0.0002)) {
        if (job.take(print) && wanted(print)) return true;
    }
    return false;
}

const auto kAny = [](const Job::Print&) { return true; };
const auto kRefined = [](const Job::Print& print) { return !print.preview; };

void testUnwanted() {
    test("job: one that was stopped is not handed out afterwards", [] {
        // A picture that is being developed when it is stopped gets finished all the same. By then nobody looks, or the window asks for another
        // view. So each is stopped by chance within the 30 ms before its first refined picture is due, half of them by rest() and half by ask().
        // In an empty room there is little to trace, and that is often while it is being developed.
        const auto empty = std::make_shared<World>();
        evenRoom(*empty, 0.5f);
        empty->finish();
        const auto setup = [&] { return empty; };
        Settings settings = fewThreads();
        settings.samples = 1 << 20;
        std::vector<double> due;
        for (int i = 0; i < 5; ++i) {
            Job job(settings);
            Job::Print print;
            const double asked = seconds();
            job.ask(setup, standard());
            CHECK(wait(job, print, kRefined));
            due.push_back(seconds() - asked);
        }
        std::sort(due.begin(), due.end());
        Dice dice(61);
        int late = 0, seen = 0, met = 0;
        for (int i = 0; i < 80; ++i) {
            Job job(settings);
            Job::Print print;
            const double asked = seconds();
            const long first = job.ask(setup, standard());
            seen += wait(job, print, kAny) && print.moment == first;
            pause(asked + due[2] - 0.03 * dice.next() - seconds());
            met += !(job.take(print) && !print.preview);
            if (i % 2) {
                job.rest();
                for (int look = 0; look < 40; ++look, pause(0.001)) late += job.take(print);
            } else {
                const long second = job.ask(setup, standard());
                CHECK(second > first);
                CHECK(wait(job, print, [&](const Job::Print& one) {
                    late += one.moment != second && !one.preview;
                    return one.moment == second;
                }));
            }
        }
        CHECK_MSG(late == 0, number(late) + " of 80 stopped pictures were handed out afterwards");
        CHECK_MSG(seen == 80, "a picture came in only " + number(seen) + " of 80 rounds");
        CHECK_MSG(met >= 40, "only " + number(met) + " of 80 were stopped before their refined picture was there");
    });
}

}

void testJob() {
    std::string why;
    if (!MetalExposure::available(&why)) {
        std::printf("The window's traced pictures are NOT tested: %s.\n", why.c_str());
        return;
    }
    testUnwanted();
}
