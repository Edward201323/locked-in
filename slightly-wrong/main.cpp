#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <map>

#include "measure.h"

namespace {

const char* const kHelp =
    "slightly_wrong check MOVES\n"
    "slightly_wrong errors [--zeros today|after]\n"
    "slightly_wrong measure MOVES ROWS.tsv [--seed 101] [--draws 100] [--zeros today|after] [--only TEXT]\n"
    "slightly_wrong film MOVES FILE --move NAME --thing THING --setting SETTING --draw N [--seed 101] [--zeros today|after]\n"
    "MOVES is the folder that record_moves.py wrote.\n";

using Options = std::map<std::string, std::string>;

const PerJoint& zerosCalled(const std::string& name) {
    if (name == "today") return kZerosToday;
    if (name == "after") return kZerosAfterFeature1;
    std::fprintf(stderr, "--zeros is today or after\n");
    std::exit(2);
}

int measure(const std::string& folder, const std::string& file, Options& options) {
    const std::vector<Planned> moves = planned(folder, options["only"]);
    const std::vector<Row> rows = measured(moves, settings(), draws(std::stoul(options["seed"]), std::stoi(options["draws"])), zerosCalled(options["zeros"]));
    std::ofstream out(file, std::ios::binary);
    out << "move\tthing\tsetting\tdraw\tworked\thow\tnumber\tunit\tturned\n";
    for (const Row& row : rows) out << asLine(row) << "\n";
    out.close();
    std::printf("%zu moves, %zu rows in %s\n", moves.size(), rows.size(), file.c_str());
    return out && !rows.empty() ? 0 : 1;
}

int film(const std::string& folder, const std::string& file, Options& options) {
    const int draw = std::stoi(options["draw"]);
    std::vector<Setting> all = settings();
    all.push_back({"nothing wrong", {}});
    for (const Planned& one : planned(folder, options["move"] + "\t" + options["thing"])) {
        if (one.move.name != options["move"] || one.move.thing != options["thing"]) continue;
        for (const Setting& setting : all) {
            if (setting.name != options["setting"]) continue;
            const Draw drawn = draws(std::stoul(options["seed"]), draw + 1).back();
            const Run run = play(one.move, errorsOf(drawn, setting.wrong, zerosCalled(options["zeros"])), file);
            for (Verdict& verdict : judge(one.move, one.right, run)) std::printf("%s\n", asLine({verdict, one.move.thing, setting.name, draw}).c_str());
            std::string error;
            const auto recorded = RecordedWorld::from(file, program().layout.arm()->robot, 1, error);
            const size_t steps = recorded ? static_cast<size_t>(recorded->steps) : 0;
            std::printf("%s: %zu of %zu steps can be read back. %s\n", file.c_str(), steps, one.move.lead.size(), error.c_str());
            return steps == one.move.lead.size() ? 0 : 1;
        }
    }
    std::fprintf(stderr, "there is no such move, thing or setting\n");
    return 2;
}

}

int run(int count, char** words) {
    const std::vector<std::string> told(words + 1, words + count);
    Options options{{"seed", "101"}, {"draws", "100"}, {"zeros", "today"}, {"only", ""}};
    std::vector<std::string> plain;
    for (size_t i = 0; i < told.size(); ++i) {
        const bool isOption = told[i].rfind("--", 0) == 0;
        if (isOption && i + 1 < told.size()) options[told[i].substr(2)] = told[i + 1], ++i;
        else plain.push_back(told[i]);
    }
    const std::string what = plain.empty() ? "" : plain[0];
    if (what == "errors" && plain.size() == 1) {
        for (const AboutError& error : kErrors) {
            std::string howFar = error.howFar;
            for (int k = 0; error.kind == Kind::Zeros && k < kGripper; ++k) {
                char one[64];
                std::snprintf(one, sizeof one, "%s %s %.3g", k == 0 ? ":" : ",", kStreamedJointNames[k], zerosCalled(options["zeros"])[k]);
                howFar += one;
            }
            std::printf("%s\t%s\t%s\t%s\n", error.name, (howFar + (error.kind == Kind::Zeros ? " degrees" : "")).c_str(), error.restsOn, error.isGuess ? "guess" : "");
        }
        return 0;
    }
    if (what == "check" && plain.size() == 2) return check(plain[1]) ? 0 : 1;
    if (what == "measure" && plain.size() == 3) return measure(plain[1], plain[2], options);
    if (what == "film" && plain.size() == 3) return film(plain[1], plain[2], options);
    std::fprintf(stderr, "%s", kHelp);
    return 2;
}

int main(int count, char** words) {
    try {
        return run(count, words);
    } catch (const std::exception& trouble) {
        std::fprintf(stderr, "%s. If the moves were recorded by an older record_moves.py, record them again\n", trouble.what());
        return 2;
    }
}
