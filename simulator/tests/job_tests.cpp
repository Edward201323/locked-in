// The window's traced pictures: what Job hands out, of which moment, and what it must not hand out any more.

#include <mach/mach.h>

#include "job_tests.h"
#include "pathtracer_testing.h"
#include "pathtracer/metal_exposure.h"
#include "pathtracer/metal_preview.h"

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

// From somewhere on a circle around the middle.
View onTheWay(double turn, int width = 1280, int height = 800) {
    return viewOf({0.9 * std::sin(turn), -0.9 * std::cos(turn), 0.45}, {0, 0, 0.09}, 0.6, width, height);
}

bool fits(const Job::Print& print, const View& view) {
    const size_t pixels = static_cast<size_t>(print.width) * print.height;
    const bool full = print.width == view.width && print.height == view.height;
    return pixels > 0 && print.width <= view.width && print.height <= view.height && print.forScreen.size() == pixels * 4 && (full || print.preview);
}

const auto kAny = [](const Job::Print&) { return true; };
const auto kRefined = [](const Job::Print& print) { return !print.preview; };

void testMoving() {
    test("job: while things move there are previews all the time, and then what stands still is refined", [] {
        const auto world = smallStudio();
        std::atomic<int> inside{0}, together{0};
        const auto setup = [&] {
            together += ++inside > 1;
            pause(0.001);
            --inside;
            return world;
        };
        Settings settings = fewThreads();
        settings.samples = 1 << 20;
        Job job(settings);
        Job::Print print;
        long last = 0, seen = 0;
        int previews = 0, back = 0, stale = 0, wrong = 0, troubles = 0;
        double longest = 0;
        for (int i = 0; i < 250; ++i) {
            const double before = seconds();
            last = job.ask(setup, onTheWay(0.01 * i));
            const bool got = job.take(print);
            longest = std::max(longest, seconds() - before);
            if (got) previews += print.preview, back += print.moment < seen, stale += !print.preview && print.moment != last, wrong += !fits(print, standard()), seen = print.moment;
            troubles += !job.trouble().empty();
            pause(0.004);
        }
        CHECK_MSG(previews >= 5, "only " + number(previews) + " previews in a second");
        CHECK(wait(job, print, [&](const Job::Print& one) {
            back += one.moment < seen, stale += !one.preview && one.moment != last, wrong += !fits(one, standard()), seen = one.moment;
            return !one.preview;
        }));
        CHECK(print.moment == last);
        CHECK_MSG(back == 0, number(back) + " prints were of an older moment than the one before");
        CHECK_MSG(stale == 0, number(stale) + " refined prints were not of the last moment");
        CHECK_MSG(wrong == 0, number(wrong) + " prints were not as large as they said, or larger than the window");
        CHECK(together == 0);
        CHECK_MSG(troubles == 0 && job.trouble().empty(), "being stopped was taken for a chip that gives up, " + number(troubles) + " times");
        CHECK_MSG(longest < 0.1, "a call took " + number(longest * 1000) + " ms");  // about a hundredth of one; but the computer may be busy
    });
    test("job: after another size none of the old one comes", [] {
        const auto world = smallStudio();
        const auto setup = [&] { return world; };
        Settings settings = fewThreads();
        settings.samples = 1 << 20;
        Job job(settings);
        Dice dice(62);
        int wrong = 0;
        for (int i = 0; i < 30; ++i) {
            Job::Print print;
            job.ask(setup, standard());
            pause(0.03 * dice.next());
            const long second = job.ask(setup, standard(800, 1000));
            CHECK(wait(job, print, kAny));
            wrong += print.moment != second || !fits(print, standard(800, 1000));
        }
        CHECK_MSG(wrong == 0, number(wrong) + " of 30 had the size from before");
    });
}

void testSlowly() {
    test("job: while things move slowly the pictures do not change in size all the time", [] {
        const auto world = smallStudio();
        Settings settings = fewThreads();
        settings.samples = 1 << 20;
        Job job(settings);
        Job::Print print;
        const auto setup = [&] { return world; };
        const auto at = [](int i) { return onTheWay(0.001 * i, 2880, 1800); };
        long last = job.ask(setup, at(0));
        CHECK(wait(job, print, kRefined));
        // Farther apart than a sharp picture takes, and closer. The first two may still be as it was before. Then as an arm that creeps gives
        // them, or a slow hand: by chance, between 40 and 150 ms.
        const std::vector<double> chance = {.075, .13, .125, .06, .095, .135, .115, .14, .13, .05, .135, .04, .115, .08, .125, .075, .07, .15, .115, .125, .125, .115, .1, .14};
        const std::vector<double> another = {.135, .08, .095, .15, .14, .12, .04, .11, .075, .14, .045, .065, .055, .095, .115, .075, .1, .125, .055, .13, .075, .04, .07, .105};
        for (const std::vector<double>& gaps : {std::vector<double>(14, 0.16), std::vector<double>(14, 0.06), chance, another}) {
            int before = 0, drops = 0, seen = 0, i = 0;
            double due = seconds();
            for (const double apart : gaps) {
                last = job.ask(setup, at(++i));
                bool some = false;
                for (due += apart; seconds() < due; pause(0.0005)) {
                    if (!job.take(print)) continue;
                    some = true;
                    // By one size it may change now and then, as the preview finds out how much it can do.
                    if (i > 2) drops += print.width < 0.75 * before, before = print.width;
                }
                seen += some && i > 2;
            }
            const std::string first = "with " + number(gaps[0]) + ", " + number(gaps[1]) + " s and so on between them ";
            CHECK_MSG(seen >= static_cast<int>(gaps.size()) - 4, first + "only " + number(seen) + " of " + number(static_cast<int>(gaps.size()) - 2) + " were shown");
            CHECK_MSG(drops <= 1, first + number(drops) + " were much smaller than the one before");
        }
        CHECK(wait(job, print, kRefined));
        CHECK(print.moment == last);
    });
}

void testStopped() {
    test("job: a preview that is stopped before it has begun is no trouble", [] {
        const auto world = smallStudio();
        const Settings settings = fewThreads();
        MetalPreview preview;
        const std::atomic<bool> stop{true};
        for (int i = 0; i < 20; ++i) {
            CHECK(!preview.take(world, onTheWay(0.01 * i), settings, 45, false, &stop));
            CHECK_MSG(preview.failure().empty(), preview.failure());
        }
        CHECK(preview.take(world, standard(), settings, 45, false, nullptr) && preview.failure().empty());
    });
}

void testLast() {
    test("job: the last print is the one that MetalExposure makes by itself, and then nothing more happens", [] {
        const auto world = smallStudio();
        std::atomic<int> setups{0};
        const auto setup = [&] { return ++setups, world; };
        const View view = standard(320, 200);
        Settings settings = fewThreads();
        settings.noise = 3;
        MetalExposure alone(world, view, settings);
        while (alone.expose(16)) {}
        const std::vector<unsigned char> wanted = alone.print();
        Job job(settings);
        Job::Print print;
        job.ask(setup, onTheWay(1, 320, 200));  // what comes before leaves nothing behind
        CHECK(wait(job, print, kRefined));
        const long moment = job.ask(setup, view);
        CHECK(wait(job, print, [](const Job::Print& one) { return one.clean; }, 20));
        CHECK(print.moment == moment && !print.preview);
        CHECK(!wanted.empty());
        CHECK_NEAR(print.samples, alone.samplesPerPixel(), 1e-9, "samples: ");
        size_t others = print.forScreen.size() != wanted.size() / 3 * 4;
        for (size_t i = 0; !others && i < wanted.size() / 3; ++i) {
            const unsigned char *screen = &print.forScreen[i * 4], *pixel = &wanted[i * 3];
            others += screen[0] != pixel[2] || screen[1] != pixel[1] || screen[2] != pixel[0] || screen[3] != 255;
        }
        CHECK_MSG(others == 0, "it is another picture");
        const int before = setups;
        int more = 0;
        for (int look = 0; look < 300; ++look, pause(0.001)) more += job.take(print);
        CHECK(more == 0 && setups == before && job.trouble().empty());
    });
}

void testOnTheWay() {
    test("job: a picture that is looked at on the way comes out the same", [] {
        const auto world = smallStudio();
        const View view = standard(960, 600);
        Settings settings = fewThreads();
        settings.noise = 0.7f;
        MetalExposure whole(world, view, settings), parts(world, view, settings);
        int steps = 0, looks = 0;
        while (whole.expose(16)) ++steps;
        parts.comeBackAfter(1);
        while (parts.expose(16)) ++looks, CHECK(!parts.print().empty());
        CHECK_MSG(looks > steps + 5, "it came back " + number(looks) + " times, and " + number(steps) + " without being asked to");
        CHECK_NEAR(parts.samplesPerPixel(), whole.samplesPerPixel(), 1e-9, "samples: ");
        CHECK(parts.print() == whole.print());
    });
}

// What the program holds of the computer's memory, which is the graphics chip's as well, in GB.
double held() {
    task_vm_info_data_t info;
    mach_msg_type_number_t count = TASK_VM_INFO_COUNT;
    CHECK(task_info(mach_task_self(), TASK_VM_INFO, reinterpret_cast<task_info_t>(&info), &count) == KERN_SUCCESS);
    return info.phys_footprint / 1e9;
}

void testRest() {
    test("job: after ten seconds of rest the memory is given back, and then all goes on as before", [] {
        const auto world = smallStudio();
        const auto setup = [&] { return world; };
        const View view = standard(2880, 1800);
        Settings settings = fewThreads();
        settings.samples = 1 << 20;
        Job job(settings);
        Job::Print print;
        job.ask(setup, view);
        CHECK(wait(job, print, kRefined));
        const double rested = seconds();
        const auto after = [&](double seconds_) {
            for (; seconds() < rested + seconds_; pause(0.01)) job.rest();  // as a window does that is put away
            return held();
        };
        const double full = after(3), soon = after(9), later = after(11);  // by the third second the chip has tidied up after itself
        const std::string is = number(full) + " GB, " + number(soon) + " after nine seconds and " + number(later) + " after eleven";
        CHECK_MSG(soon > full - 0.1, "it was given back too soon: " + is);
        CHECK_MSG(later < full - 0.9, "too much is held: " + is);
        const double before = seconds();
        const long moment = job.ask(setup, view);
        CHECK_MSG(seconds() - before < 0.1, "a call took " + number((seconds() - before) * 1000) + " ms");
        CHECK(wait(job, print, kRefined));
        CHECK(print.moment == moment && fits(print, view) && job.trouble().empty());
    });
}

// The chip loses all that it is given from now on, until there is trouble.
void breakDown(const Job& job) {
    setenv("SO101_FAIL_METAL", "0+", 1);
    for (const double until = seconds() + 5; job.trouble().empty() && seconds() < until; pause(0.0002)) {}
    CHECK(!job.trouble().empty());
}

void testTrouble() {
    Settings settings = fewThreads();
    settings.samples = 1 << 20;
    const auto world = smallStudio();
    test("job: a chip that gives up is reported, left alone for two seconds and then tried again with the newest wish", [&] {
        std::atomic<int> setups{0};
        const auto setup = [&] { return ++setups, world; };
        Job job(settings);
        Job::Print print;
        job.ask(setup, standard());
        breakDown(job);
        const double gaveUp = seconds();
        CHECK(!job.take(print));
        unsetenv("SO101_FAIL_METAL");
        const int before = setups;
        int early = 0;
        long last = 0;
        for (int i = 0; seconds() < gaveUp + 1.8; ++i) last = job.ask(setup, onTheWay(0.01 * i)), pause(0.01), early += job.take(print);
        CHECK(early == 0 && setups == before && !job.trouble().empty());
        int others = 0;
        CHECK(wait(job, print, [&](const Job::Print& one) { return others += one.moment != last, !one.preview; }));
        CHECK_MSG(others == 0 && print.moment == last, "after the trouble something else was shown than what was asked for last");
        CHECK(job.trouble().empty());
    });
    test("job: a view that stands still comes back by itself after trouble, also if the chip needs longer", [&] {
        Job job(settings);
        Job::Print print;
        setenv("SO101_FAIL_METAL", "0+", 1);  // from the first piece, as with a preview on screen it would be no trouble
        const long moment = job.ask([&] { return world; }, standard());
        breakDown(job);
        const double gaveUp = seconds();
        while (seconds() < gaveUp + 2.5) pause(0.01);
        CHECK(!job.take(print) && !job.trouble().empty() && !job.stuck());
        unsetenv("SO101_FAIL_METAL");
        CHECK(wait(job, print, kRefined));
        const double after = seconds() - gaveUp;
        CHECK_MSG(after > 5.5 && after < 7.5, "it came back after " + number(after) + " s, not after two and then four");
        CHECK(print.moment == moment && job.trouble().empty());
    });
    test("job: shapes that the chip did not take in are given to it again", [&] {
        Job job(settings);
        Job::Print print;
        const auto fresh = smallStudio();  // no other test has given it these
        setenv("SO101_FAIL_METAL", "0+", 1);
        const long moment = job.ask([&] { return fresh; }, standard());
        breakDown(job);
        unsetenv("SO101_FAIL_METAL");
        CHECK(wait(job, print, kRefined));
        CHECK(print.moment == moment && job.trouble().empty());
    });
    test("job: if only the refined picture fails, the best there is stays without trouble, and it is tried again", [&] {
        Job job(settings);
        Job::Print print, best;
        int troubles = 0, others = 0;
        // Whatever comes until then has to be a preview of the moment, and none smaller than the one before.
        const auto until = [&](double when, long moment) {
            for (; seconds() < when; pause(0.001)) {
                troubles += !job.trouble().empty();
                if (!job.take(print)) continue;
                others += !print.preview || print.moment != moment || print.width < best.width;
                std::swap(best, print);
            }
        };
        const auto comesBack = [&](double from, double to, long moment, double soonest, double latest, const char* what) {
            until(from + to, moment);
            unsetenv("SO101_FAIL_METAL");
            const int before = troubles;
            CHECK(wait(job, print, [&](const Job::Print& one) { return troubles += !job.trouble().empty(), one.moment == moment && !one.preview; }, 10));
            const double after = seconds() - from;
            CHECK_MSG(after > soonest && after < latest && troubles == before, std::string(what) + ": it came after " + number(after) + " s");
        };
        setenv("SO101_FAIL_METAL", "r1+", 1);
        double asked = seconds();
        long moment = job.ask([&] { return world; }, standard());
        until(asked + 1, moment);
        const std::vector<unsigned char> sharp = best.forScreen;
        CHECK_MSG(best.width == standard().width && !sharp.empty(), "the last preview is " + number(best.width) + " wide");
        CHECK(!job.stuck());  // one failure may be chance
        until(asked + 2.5, moment);
        CHECK(job.stuck());
        CHECK_MSG(best.forScreen == sharp, "what was on screen has changed");
        comesBack(asked, 2.6, moment, 5.5, 7.5, "after two failures in a row");
        // For something else that is asked for the chip is left alone just as long, but not longer because it had failed twice.
        setenv("SO101_FAIL_METAL", "r1+", 1);
        asked = seconds(), best = {};
        moment = job.ask([&] { return world; }, onTheWay(0.3));
        until(asked + 2.6, moment);
        CHECK(job.stuck());
        asked = seconds(), best = {};
        moment = job.ask([&] { return world; }, onTheWay(0.6));
        CHECK(!job.stuck());
        comesBack(asked, 0, moment, 1.4, 2.6, "asked for half a second after a failure");
        // Half way it is begun again from nothing, and nobody is to see that.
        double samples = print.samples;
        for (const double end = seconds() + 0.5; seconds() < end; pause(0.001)) if (job.take(print)) samples = print.samples;
        setenv("SO101_FAIL_METAL", "r1+", 1);
        asked = seconds();
        int back = 0, more = 0;
        for (; seconds() < asked + 10 && !more; pause(0.001)) {
            if (seconds() > asked + 1) unsetenv("SO101_FAIL_METAL");
            troubles += !job.trouble().empty();
            if (!job.take(print)) continue;
            back += print.preview || print.samples < samples, more += seconds() > asked + 1.5;
            samples = print.samples;
        }
        CHECK_MSG(more && !back, "after a failure half way " + number(back) + " prints were worse than the one before");
        CHECK(!job.stuck());
        CHECK_MSG(others == 0, number(others) + " prints were worse than the one before, or of something else");
        CHECK_MSG(troubles == 0, "it was called trouble");
    });
    test("job: after a rest nothing comes back by itself", [&] {
        std::atomic<int> setups{0};
        Job job(settings);
        Job::Print print;
        job.ask([&] { return ++setups, world; }, standard());
        breakDown(job);
        unsetenv("SO101_FAIL_METAL");
        job.rest();
        const int before = setups;
        pause(2.3);
        CHECK(!job.take(print) && setups == before);
    });
}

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
    testMoving();
    testSlowly();
    testStopped();
    testLast();
    testOnTheWay();
    testUnwanted();
    testRest();
    testTrouble();
}
