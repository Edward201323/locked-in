#include "measure.h"

#include <algorithm>
#include <atomic>
#include <cstdio>
#include <mutex>
#include <thread>

void inThreads(size_t count, const std::function<void(size_t)>& work) {
    std::atomic<size_t> next{0};
    std::vector<std::thread> threads(std::max(1u, std::thread::hardware_concurrency()));
    for (std::thread& thread : threads) {
        thread = std::thread([&] {
            for (size_t i = next++; i < count; i = next++) work(i);
        });
    }
    for (std::thread& thread : threads) thread.join();
}

std::vector<Planned> planned(const std::string& movesFolder, const std::string& only) {
    std::vector<Planning> plans = recordedMoves(movesFolder);
    for (const auto& more : {takes(), stacks()}) plans.insert(plans.end(), more.begin(), more.end());
    const auto isUnwanted = [&](const Planning& plan) { return (plan.name + "\t" + plan.thing).find(only) == std::string::npos; };
    plans.erase(std::remove_if(plans.begin(), plans.end(), isUnwanted), plans.end());
    std::vector<Planned> all(plans.size());
    program();
    inThreads(plans.size(), [&](size_t i) {
        Move move = plans[i].make();
        move.name = plans[i].name, move.thing = plans[i].thing;
        all[i].right = play(move, {});
        all[i].move = std::move(move);
    });
    std::vector<Planned> wanted;
    for (Planned& one : all) {
        if (one.move.isRefused) std::printf("no move: Grab refuses %s, it %s\n", one.move.thing.c_str(), one.move.trouble.c_str());
        else wanted.push_back(std::move(one));
    }
    return wanted;
}

std::vector<Setting> settings() {
    const Kinds everything = kindsOf({Group::LikeTheGrabs});
    std::vector<Setting> all{
        {"everything wrong", everything},
        {"and width and jaw", kindsOf({Group::LikeTheGrabs, Group::AddedLater})},
        {"and the thing's own", kindsOf({Group::LikeTheGrabs, Group::OfTheThing})},
    };
    for (const Kind right : everything) {
        Kinds wrong = everything;
        wrong.erase(right);
        all.push_back({std::string("all but ") + about(right).name, wrong});
    }
    return all;
}

std::vector<Row> measured(const std::vector<Planned>& moves, const std::vector<Setting>& settings, const std::vector<Draw>& draws,
                          const PerJoint& zeroDegrees) {
    const size_t perSetting = draws.size(), perMove = 1 + settings.size() * perSetting;
    std::vector<std::vector<Row>> rows(moves.size() * perMove);
    std::atomic<size_t> done{0};
    const size_t tenth = std::max<size_t>(1, rows.size() / 10);
    inThreads(rows.size(), [&](size_t i) {
        const Planned& one = moves[i / perMove];
        const size_t n = i % perMove;
        const bool isRight = n == 0;
        const Setting setting = isRight ? Setting{"nothing wrong", {}} : settings[(n - 1) / perSetting];
        const int draw = isRight ? 0 : static_cast<int>((n - 1) % perSetting);
        const Run run = play(one.move, errorsOf(draws[draw], setting.wrong, zeroDegrees));
        for (Verdict& verdict : judge(one.move, one.right, run)) rows[i].push_back({std::move(verdict), one.move.thing, setting.name, draw});
        const size_t played = ++done;
        if (played % tenth == 0 && perMove > perSetting + 1) std::fprintf(stderr, "%zu of %zu moves played\n", played, rows.size());
    });
    std::vector<Row> all;
    for (std::vector<Row>& some : rows) std::move(some.begin(), some.end(), std::back_inserter(all));
    return all;
}

std::string asLine(const Row& row) {
    char numbers[96];
    std::snprintf(numbers, sizeof numbers, "%.4f\t%s\t%.3f", row.verdict.number, row.verdict.unit, row.verdict.turnedDegrees);
    return row.verdict.move + "\t" + row.thing + "\t" + row.setting + "\t" + std::to_string(row.draw) + "\t" +
           (row.verdict.hasWorked ? "1" : "0") + "\t" + row.verdict.how + "\t" + numbers;
}
