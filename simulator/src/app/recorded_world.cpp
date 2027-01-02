#include "recorded_world.h"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <ctime>
#include <limits>
#include <set>
#include <sstream>
#include <utility>


#include "recorded_samples.h"
#include "scratch_folder.h"

namespace fs = std::filesystem;

namespace {

const std::string kMark = "#w ";
const char* const kExact = " %.17g";
const std::string kSamplesAreMadeHere = "# made with the simulator:";
const char kDigits[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
const size_t kBytesInLine = 30000;
const double kMostStepsUntilNext = 240;

std::string encoded(const std::string& bytes) {
    std::string text;
    for (size_t i = 0; i < bytes.size(); i += 3) {
        unsigned three = 0;
        for (size_t k = 0; k < 3; ++k) three = three << 8 | (i + k < bytes.size() ? static_cast<unsigned char>(bytes[i + k]) : 0);
        for (size_t k = 0; k < 4; ++k) text += i + k <= bytes.size() ? kDigits[three >> (18 - 6 * k) & 63] : '=';
    }
    return text;
}

std::string decoded(const std::string& text) {
    std::string bytes;
    unsigned held = 0;
    int bits = 0;
    for (const char digit : text) {
        const char* const found = std::find(std::begin(kDigits), std::end(kDigits) - 1, digit);
        if (found == std::end(kDigits) - 1) break;
        held = held << 6 | static_cast<unsigned>(found - kDigits);
        bits += 6;
        if (bits < 8) continue;
        bits -= 8;
        bytes += static_cast<char>(held >> bits & 255);
    }
    return bytes;
}

std::string wholeFile(const fs::path& path) {
    std::ifstream file(path, std::ios::binary);
    std::ostringstream text;
    text << file.rdbuf();
    return text.str();
}

std::vector<double> numbersIn(std::istringstream& words) {
    std::vector<double> values;
    for (std::string word; words >> word;) {
        char* end = nullptr;
        values.push_back(std::strtod(word.c_str(), &end));
        if (*end) return {};
    }
    return values;
}

const char* const kSpaces = " \t\n\v\f\r";

bool isLineOfSamples(const std::string& line) { return line.find_first_not_of(kSpaces) != std::string::npos && line[0] != '#'; }

std::string wholeNumberIn(const std::string& word) {
    if (word.empty() || word.find_first_not_of("0123456789") != std::string::npos) return "";
    return word.substr(std::min(word.find_first_not_of('0'), word.size() - 1));
}

bool isMadeByHandOrSliders(const std::string& maker) { return isHandOrSliders(makerNamed(maker)); }

// Recordings from before the worlds noted who made a pose say "sliders" also where Grab had left the arm.
class PoseAtStart {
public:
    void read(const std::string& line) {
        const auto begins = [&](const std::string& with) { return line.rfind(with, 0) == 0; };
        isMadeHere_ = isMadeHere_ || begins(kSamplesAreMadeHere);
        beganWithPlay_ = beganWithPlay_ || begins(kMark + "begins 0 ");
        wasPlaying_ = wasPlaying_ || begins(kMark + "start 0 ");
        if (begins(kMark + "scene ")) scene_ += " " + line.substr(kMark.size() + std::string("scene ").size());
    }
    bool mayBeOfGrab() const {
        if (!isMadeHere_) return false;
        std::string scene = scene_;
        std::replace_if(scene.begin(), scene.end(), [](char c) { return std::string(kSpaces).find(c) != std::string::npos; }, ' ');
        int followers = 0;
        bool isNoted = false, isPosed = false;
        std::istringstream tags(scene);
        for (std::string tag; std::getline(tags, tag, '<');) {
            const auto has = [&](const char* words) { return tag.find(words) != std::string::npos; };
            if (!has(" follows_arm=\"true\"")) continue;
            ++followers;
            isNoted = has(" joints_by=\"");
            isPosed = has(" joints=\"");
        }
        return followers != 1 || (!isNoted && (isPosed || (wasPlaying_ && !beganWithPlay_)));
    }

private:
    bool isMadeHere_ = false, beganWithPlay_ = false, wasPlaying_ = false;
    std::string scene_;
};

struct WorldLine {
    std::string kind;
    long step = 0;
    int part = 0;
    std::istringstream words;

    std::string rest() {
        std::string text;
        std::getline(words >> std::ws, text);
        return text;
    }
};

std::optional<WorldLine> worldLineFrom(const std::string& text) {
    std::optional<WorldLine> line;
    if (!RecordedWorld::isLineOfWorld(text)) return line;
    line.emplace();
    line->words.str(text.substr(kMark.size()));
    if (!(line->words >> line->kind >> line->step >> line->part)) line.reset();
    return line;
}

physics::Pose poseFrom(const std::vector<double>& values) {
    const double size = std::sqrt(values[3] * values[3] + values[4] * values[4] + values[5] * values[5] + values[6] * values[6]);
    return {{values[0], values[1], values[2]}, {values[3] / size, values[4] / size, values[5] / size, values[6] / size}};
}

}

void Track::add(long step, std::vector<double> values) {
    if (!steps_.empty() && (step < steps_.back() || values.size() != values_.back().size())) return;
    if (!steps_.empty() && step == steps_.back()) {
        values_.back() = std::move(values);
        return;
    }
    steps_.push_back(step);
    values_.push_back(std::move(values));
}

std::vector<double> Track::between(double step) const {
    const size_t next = std::upper_bound(steps_.begin(), steps_.end(), step, [](double at, long key) { return at < key; }) - steps_.begin();
    if (next == 0) return values_.front();
    if (next == steps_.size()) return values_.back();
    std::vector<double> values = values_[next - 1];
    const double share = (step - steps_[next - 1]) / (steps_[next] - steps_[next - 1]);
    for (size_t i = 0; i < values.size(); ++i) values[i] += share * (values_[next][i] - values[i]);
    return values;
}

std::vector<double> Track::until(long step) const {
    const size_t next = std::upper_bound(steps_.begin(), steps_.end(), step) - steps_.begin();
    return values_[next == 0 ? 0 : next - 1];
}

bool RecordedWorld::isLineOfWorld(const std::string& line) { return line.rfind(kMark, 0) == 0; }

bool RecordedWorld::isAtEndOf(const fs::path& file) {
    const std::streamoff kTailBytes = 1024;
    std::ifstream in(file, std::ios::binary);
    in.seekg(0, std::ios::end);
    const std::streamoff start = std::max<std::streamoff>(0, in.tellg() - kTailBytes);
    in.seekg(start);
    std::string line;
    if (start > 0) std::getline(in, line);
    while (std::getline(in, line)) {
        if (isLineOfWorld(line)) return true;
    }
    return false;
}

bool RecordedWorld::isIn(const fs::path& file) {
    std::ifstream in(file);
    std::string line;
    while (std::getline(in, line)) {
        if (line.rfind(kMark + "scene", 0) == 0) return true;
    }
    return false;
}

bool RecordedWorld::mayMoveRealArm(const fs::path& file, const Arm& arm) {
    std::ifstream in(file, std::ios::binary);
    bool hasSamples = false, hasWorld = false;
    std::set<std::string> tied;
    std::map<std::string, std::set<std::string>> makers;
    PoseAtStart poseAtStart;
    HowItWasMade how;
    for (std::string line; std::getline(in, line);) {
        hasSamples = hasSamples || isLineOfSamples(line);
        poseAtStart.read(line);
        how.read(line);
        if (!isLineOfWorld(line)) continue;
        hasWorld = true;
        std::istringstream words(line.substr(kMark.size()));
        std::string kind, step, part, maker, more;
        if (!(words >> kind) || (kind != "tied" && kind != "made_by")) continue;
        words >> step >> part;
        const std::string ofPart = wholeNumberIn(part);
        const bool hasMaker = static_cast<bool>(words >> maker);
        if (ofPart.empty() || wholeNumberIn(step).empty() || hasMaker != (kind == "made_by") || words >> more) return false;
        if (kind == "tied") tied.insert(ofPart);
        if (kind == "made_by") makers[ofPart].insert(maker);
    }
    if (!how.isReadable()) return false;
    if (!hasWorld) return true;
    if (!hasSamples || tied.size() != 1 || poseAtStart.mayBeOfGrab()) return false;
    const std::set<std::string>& ofArm = makers[*tied.begin()];
    const bool wouldJump = ofArm.size() > 1 && !how.hasZerosOf(arm);
    return !ofArm.empty() && !wouldJump && std::all_of(ofArm.begin(), ofArm.end(), isMadeByHandOrSliders);
}

double RecordedWorld::secondsIn(const std::string& line) {
    long step = 0;
    if (!isLineOfWorld(line) || std::sscanf(line.c_str(), "#w %*s %ld", &step) != 1) return 0;
    const bool isOfWorld = line.rfind(kMark + "scene", 0) == 0 || line.rfind(kMark + "stl", 0) == 0;
    return isOfWorld ? 0 : step / physics::World::kStepsPerSecond;
}

std::vector<std::string> RecordedWorld::armsLedIn(const fs::path& file) {
    std::ifstream in(file);
    std::map<int, std::string> nameOf;
    std::vector<int> led;
    int tied = -1;
    bool hasSamples = false, tiedIsMadeByOthers = false;
    for (std::string line; std::getline(in, line);) {
        hasSamples = hasSamples || isLineOfSamples(line);
        std::optional<WorldLine> ofWorld = worldLineFrom(line);
        if (!ofWorld) continue;
        const int part = ofWorld->part;
        if (ofWorld->kind == "tied") tied = part;
        if (ofWorld->kind == "arm") nameOf[part] = ofWorld->rest();
        if (ofWorld->kind != "made_by") continue;
        const std::string maker = ofWorld->rest();
        if (maker == wordFor(MadeBy::Nothing)) continue;
        if (std::count(led.begin(), led.end(), part) == 0) led.push_back(part);
        tiedIsMadeByOthers = tiedIsMadeByOthers || (part == tied && !isMadeByHandOrSliders(maker));
    }
    std::vector<std::string> names;
    for (const int part : led) {
        const bool isInSamples = hasSamples && part == tied && !tiedIsMadeByOthers;
        if (!isInSamples && nameOf.count(part)) names.push_back(nameOf[part]);
    }
    return names;
}

std::string RecordedWorld::armOfSamplesIn(const fs::path& file) {
    std::ifstream in(file);
    std::map<int, std::string> nameOf;
    std::optional<int> tied;
    bool hasSamples = false;
    for (std::string line; std::getline(in, line);) {
        hasSamples = hasSamples || isLineOfSamples(line);
        std::optional<WorldLine> ofWorld = worldLineFrom(line);
        if (!ofWorld) continue;
        if (ofWorld->kind == "tied") tied = ofWorld->part;
        if (ofWorld->kind != "arm") continue;
        const std::string name = ofWorld->rest();
        if (ofWorld->words) nameOf[ofWorld->part] = name;
    }
    return hasSamples && tied && nameOf.count(*tied) ? nameOf[*tied] : "";
}

std::vector<RecordedMoves::Moment> RecordedWorld::movesToldTo(const std::string& armName, const fs::path& file) {
    std::ifstream in(file);
    std::vector<RecordedMoves::Moment> moves;
    std::optional<int> wanted;
    long last = 0, end = 0;
    const auto secondsOf = [](long step) { return step * physics::World::kStepSeconds; };
    const auto holdUntil = [&](long step) {
        if (!moves.empty() && step > last) moves.push_back({secondsOf(step), moves.back().joints});
    };
    for (std::string line; std::getline(in, line);) {
        const bool isCutOff = in.eof();
        if (isCutOff) continue;
        std::optional<WorldLine> ofWorld = worldLineFrom(line);
        if (!ofWorld) continue;
        const long step = ofWorld->step;
        if (ofWorld->kind == "until") end = step;
        if (ofWorld->kind == "arm" && ofWorld->rest() == armName && !wanted) wanted = ofWorld->part;
        if (ofWorld->kind != "told" || !wanted || ofWorld->part != *wanted) continue;
        std::vector<double> joints = numbersIn(ofWorld->words);
        if (joints.empty()) continue;
        joints.pop_back();
        holdUntil(step - 1);
        moves.push_back({secondsOf(step), std::move(joints)});
        last = step;
    }
    holdUntil(end);
    if (moves.empty()) return moves;
    const double first = moves.front().seconds;
    for (RecordedMoves::Moment& moment : moves) moment.seconds -= first;
    return moves;
}

std::shared_ptr<const RecordedWorld> RecordedWorld::from(const fs::path& file, const std::shared_ptr<const RobotModel>& robot, int firstId,
                                                         std::string& error) {
    auto recorded = std::make_shared<RecordedWorld>();
    std::ifstream in(file);
    if (!in) {
        error = "it is not there any more";
        return nullptr;
    }
    ScratchFolder scratch;
    std::ofstream scene(scratch.path / kSceneFile);
    std::map<std::string, std::ofstream> meshes;
    std::map<size_t, OfPart> parts;
    for (std::string line; std::getline(in, line);) {
        const bool isCutOff = in.eof();
        if (!isLineOfWorld(line) || isCutOff) continue;
        std::istringstream words(line.substr(kMark.size()));
        std::string kind;
        words >> kind;
        if (kind == "scene") {
            const size_t afterMarkAndKind = kMark.size() + std::string("scene ").size();
            scene << line.substr(std::min(line.size(), afterMarkAndKind)) << "\n";
            continue;
        }
        if (kind == "stl") {
            std::string bytes, name;
            words >> bytes >> std::ws;
            std::getline(words, name);
            const std::string plain = fs::path(name).filename().string();
            if (!meshes.count(plain)) meshes[plain].open(scratch.path / plain, std::ios::binary);
            meshes[plain] << decoded(bytes);
            continue;
        }
        long step = 0;
        size_t part = 0;
        if (!(words >> step >> part) || step < 0 || part >= kMostPartsInScene) continue;
        recorded->steps = std::max(recorded->steps, step);
        OfPart& of = parts[part];
        if (kind == "made_by") {
            std::string word;
            words >> word;
            of.makers.push_back(makerNamed(word));
            continue;
        }
        if (kind == "begins") recorded->beganWithPlay = true;
        std::vector<double> values = numbersIn(words);
        const size_t joints = robot->robot->joints.size();
        if (kind == "start" && values.size() == joints) of.start = std::move(values);
        if (kind == "told" && values.size() == joints + 1) of.told.add(step, std::move(values));
        const bool isCount = values.size() == 1 && values[0] >= 1 && values[0] <= kMostStepsUntilNext;
        if (kind == "steps_until_next" && isCount) of.stepsUntilNext.add(step, std::move(values));
        if (kind == "loosens_gently" && values.size() == 1) {
            if (step > 0 && of.loosensGently.isEmpty()) of.loosensGently.add(0, {0});
            of.loosensGently.add(step, std::move(values));
        }
        if (kind == "at" && values.size() == 7) of.place.add(step, std::move(values));
        if (kind == "opened" && values.size() == 8) of.opening.add(step, std::move(values));
        if (kind == "joints" && values.size() == joints) of.joints.add(step, std::move(values));
    }
    scene.close();
    for (auto& [name, mesh] : meshes) mesh.close();
    const std::atomic<bool> goesOn{false};
    if (!openScene(scratch.path, robot, firstId, goesOn, recorded->scene, error)) return nullptr;
    recorded->parts.resize(recorded->scene.layout.parts.size());
    for (auto& [part, of] : parts) {
        if (part < recorded->parts.size()) recorded->parts[part] = std::move(of);
    }
    return recorded;
}

std::shared_ptr<const RecordedWorld> RecordedWorld::ofMoves(const RecordedMoves& moves, const SceneLayout& around) {
    const auto follower = std::find_if(around.parts.begin(), around.parts.end(), [](const Part& part) { return part.followsArm; });
    if (follower == around.parts.end()) return nullptr;
    auto recorded = std::make_shared<RecordedWorld>();
    recorded->scene.layout = around;
    recorded->parts.resize(around.parts.size());
    recorded->steps = std::lround(moves.seconds() * physics::World::kStepsPerSecond);
    Track& joints = recorded->parts[follower - around.parts.begin()].joints;
    for (long step = 0; step <= recorded->steps; ++step) joints.add(step, moves.jointsAt(step * physics::World::kStepSeconds));
    return recorded;
}

std::optional<ArmLead> RecordedWorld::leadAt(size_t part, long step) const {
    if (part >= parts.size() || parts[part].told.isEmpty()) return std::nullopt;
    std::vector<double> values = parts[part].told.until(step);
    const bool isMeasured = values.back() != 0;
    values.pop_back();
    ArmLead lead{std::move(values), isMeasured, MadeBy::Recording};
    const Track& stepsUntilNext = parts[part].stepsUntilNext;
    if (!stepsUntilNext.isEmpty()) lead.stepsUntilNext = static_cast<int>(stepsUntilNext.until(step)[0]);
    const Track& loosensGently = parts[part].loosensGently;
    lead.loosensGently = !loosensGently.isEmpty() && loosensGently.until(step)[0] != 0;
    return lead;
}

physics::Pose RecordedWorld::placeAt(size_t part, double step) const { return poseFrom(parts[part].place.between(step)); }

physics::Pose RecordedWorld::openedAt(size_t part, double step) const { return poseFrom(parts[part].opening.between(step)); }

size_t RecordedWorld::indexOf(int partId) const {
    const auto found = std::find_if(scene.layout.parts.begin(), scene.layout.parts.end(), [&](const Part& part) { return part.id == partId; });
    return found - scene.layout.parts.begin();
}

void WorldRecorder::StraightLines::beginAt(const Key& key) {
    key_ = key;
    least_.assign(key.values.size(), -std::numeric_limits<double>::infinity());
    most_.assign(key.values.size(), std::numeric_limits<double>::infinity());
}

void WorldRecorder::StraightLines::add(long step, const std::vector<double>& values, const std::vector<double>& allowed, std::vector<Key>& out) {
    if (key_.values.empty()) {
        beginAt({step, values});
        out.push_back(key_);
        last_ = key_;
        return;
    }
    if (step == last_.step) return;
    const auto risesTo = [&](size_t i) { return (values[i] - key_.values[i]) / (step - key_.step); };
    for (size_t i = 0; i < values.size(); ++i) {
        if (risesTo(i) >= least_[i] && risesTo(i) <= most_[i]) continue;
        beginAt(last_);
        out.push_back(key_);
        break;
    }
    for (size_t i = 0; i < values.size(); ++i) {
        const double off = allowed[std::min(i, allowed.size() - 1)] / (step - key_.step);
        least_[i] = std::max(least_[i], risesTo(i) - off);
        most_[i] = std::min(most_[i], risesTo(i) + off);
    }
    last_ = {step, values};
}

void WorldRecorder::StraightLines::writeUntilNow(std::vector<Key>& out) {
    if (last_.step == key_.step || last_.values == key_.values) return;
    beginAt(last_);
    out.push_back(key_);
}

const std::array<WorldRecorder::Kind, 3> WorldRecorder::kKinds = {{
    {"at", " %.6f", {3e-5, 3e-5, 3e-5, 5e-5}},
    {"opened", " %.6f", {3e-5, 3e-5, 3e-5, 5e-5, 5e-5, 5e-5, 5e-5, 1e-4}},
    {"joints", " %.6f", {2e-5}},
}};

bool WorldRecorder::begin(const fs::path& file, const SavedScene& scene, std::string& error) {
    *this = {};
    ScratchFolder scratch;
    const fs::path folder = scratch.path / "world";
    if (!saveScene(folder, scene, error)) return false;
    file_ = file;
    std::error_code failed;
    fs::create_directories(file.parent_path(), failed);
    out_.open(file, std::ios::binary);
    std::istringstream xml(wholeFile(folder / kSceneFile));
    for (std::string line; std::getline(xml, line);) out_ << kMark << "scene " << line << "\n";
    for (const fs::directory_entry& entry : fs::directory_iterator(folder)) {
        if (!entry.is_regular_file() || entry.path().filename() == kSceneFile) continue;
        const std::string bytes = wholeFile(entry.path());
        for (size_t from = 0; from < bytes.size(); from += kBytesInLine) {
            out_ << kMark << "stl " << encoded(bytes.substr(from, kBytesInLine)) << " " << entry.path().filename().string() << "\n";
        }
    }
    const std::vector<Part>& parts = scene.layout.parts;
    for (size_t i = 0; i < parts.size(); ++i) {
        indexOfPart_[parts[i].id] = static_cast<int>(i);
        if (parts[i].followsArm) {
            follower_ = parts[i].id;
            out_ << kMark << "tied 0 " << i << "\n";
        }
        if (parts[i].robot) out_ << kMark << "arm 0 " << i << " " << parts[i].name << "\n";
    }
    out_.flush();
    if (out_) return true;
    error = "the file can't be written";
    return false;
}

void WorldRecorder::writeLine(const char* word, int part, const std::vector<double>& values, const char* format, long step) {
    std::string line = kMark + word + " " + std::to_string(step) + " " + std::to_string(part);
    char number[40];
    for (const double value : values) {
        std::snprintf(number, sizeof number, format, value);
        line += number;
    }
    out_ << line << "\n";
}

void WorldRecorder::beginsWithPlay() {
    if (step_ == 0) out_ << kMark << "begins 0 0 1\n";
}

void WorldRecorder::startsAt(int partId, const std::vector<double>& joints) { writeLine("start", indexOfPart_.at(partId), joints, kExact, step_); }

void WorldRecorder::noteMaker(int partId, MadeBy maker) {
    const auto before = makerBefore_.find(partId);
    if (before != makerBefore_.end() && before->second == maker) return;
    out_ << kMark << "made_by " << step_ << " " << indexOfPart_.at(partId) << " " << wordFor(maker) << "\n";
    makerBefore_[partId] = maker;
}

void WorldRecorder::followerIsMadeBy(MadeBy maker) {
    if (follower_ != 0) noteMaker(follower_, maker);
}

void WorldRecorder::told(int partId, const ArmLead& lead, MadeBy maker) {
    const int part = indexOfPart_.at(partId);
    const auto before = toldBefore_.find(partId);
    const bool isNew = before == toldBefore_.end() || before->second.joints != lead.joints || before->second.isMeasured != lead.isMeasured ||
                       before->second.loosensGently != lead.loosensGently;
    if (!isNew) return;
    if (partId == follower_ && firstPoseMadeBy_) noteMaker(partId, *std::exchange(firstPoseMadeBy_, std::nullopt));
    noteMaker(partId, maker);
    if (lead.stepsUntilNext && stepsUntilNextBefore_[partId] != *lead.stepsUntilNext) {
        stepsUntilNextBefore_[partId] = *lead.stepsUntilNext;
        out_ << kMark << "steps_until_next " << step_ << " " << part << " " << *lead.stepsUntilNext << "\n";
    }
    const bool loosenedGently = before != toldBefore_.end() && before->second.loosensGently;
    if (lead.loosensGently != loosenedGently) out_ << kMark << "loosens_gently " << step_ << " " << part << " " << lead.loosensGently << "\n";
    std::vector<double> values = lead.joints;
    values.push_back(lead.isMeasured ? 1 : 0);
    writeLine("told", part, values, kExact, step_);
    toldBefore_[partId] = lead;
}

void WorldRecorder::note(int kind, int partId, const std::vector<double>& values) {
    const int part = indexOfPart_.at(partId);
    std::vector<StraightLines::Key> keys;
    lines_[{kind, part}].add(step_, values, kKinds[kind].allowed, keys);
    write(kind, part, keys);
}

void WorldRecorder::write(int kind, int part, const std::vector<StraightLines::Key>& keys) {
    for (const StraightLines::Key& key : keys) writeLine(kKinds[kind].word, part, key.values, kKinds[kind].format, key.step);
}

std::vector<double> WorldRecorder::valuesOf(int partId, const physics::Pose& pose) {
    physics::Quat turn = pose.turn;
    const auto before = turnBefore_.find(partId);
    if (before != turnBefore_.end()) {
        const physics::Quat& last = before->second;
        if (turn.w * last.w + turn.x * last.x + turn.y * last.y + turn.z * last.z < 0) turn = {-turn.w, -turn.x, -turn.y, -turn.z};
    }
    turnBefore_[partId] = turn;
    return {pose.position.x, pose.position.y, pose.position.z, turn.w, turn.x, turn.y, turn.z};
}

void WorldRecorder::isAt(int partId, const physics::Pose& pose) { note(kPlace, partId, valuesOf(partId, pose)); }

void WorldRecorder::isOpen(int partId, const physics::Pose& pose, double share) {
    const int kMovingPiece = -1;
    std::vector<double> values = valuesOf(kMovingPiece * partId, pose);
    values.push_back(share);
    note(kOpening, partId, values);
}

void WorldRecorder::hasJoints(int partId, const std::vector<double>& joints) { note(kJoints, partId, joints); }

void WorldRecorder::stepIsDone() {
    ++step_;
    if (step_ % static_cast<long>(physics::World::kStepsPerSecond) != 0) return;
    writeUntilNow();
    out_.flush();
}

void WorldRecorder::writeUntilNow() {
    for (auto& [which, lines] : lines_) {
        std::vector<StraightLines::Key> keys;
        lines.writeUntilNow(keys);
        write(which.first, which.second, keys);
    }
    out_ << kMark << "until " << step_ << " 0\n";
}

bool WorldRecorder::finish(std::string& error) {
    writeUntilNow();
    out_.close();
    if (!out_.fail()) return true;
    error = "the file could not be written to its end";
    return false;
}

bool addRecordedWorld(const fs::path& ofWorld, const fs::path& toRecording, std::string& error) {
    std::ifstream from(ofWorld, std::ios::binary);
    std::ofstream to(toRecording, std::ios::binary | std::ios::app);
    to << from.rdbuf();
    to.close();
    std::error_code ignored;
    if (from && !to.fail()) {
        fs::remove(ofWorld, ignored);
        return true;
    }
    error = "its world could not be added to it";
    return false;
}

namespace {

class ToldInPictures {
public:
    void add(long step, std::vector<double> joints) {
        if (!joints.empty()) joints.pop_back();
        told_.push_back({step * physics::World::kStepSeconds, std::move(joints)});
    }

    std::vector<double> jointsAt(double secondsFromFirst) const {
        const double kLongestPictureSeconds = 1.0 / 30;
        const double at = told_.front().seconds + secondsFromFirst;
        const auto after = std::upper_bound(told_.begin(), told_.end(), at, [](double time, const Told& told) { return time < told.seconds; });
        const Told& now = *std::prev(after);
        if (&now == &told_.front()) return now.joints;
        const Told& before = *std::prev(after, 2);
        const double lasts = after == told_.end() ? kLongestPictureSeconds : std::min(after->seconds - now.seconds, kLongestPictureSeconds);
        const double share = std::min((at - now.seconds) / lasts, 1.0);
        std::vector<double> joints = before.joints;
        for (size_t i = 0; i < joints.size(); ++i) joints[i] += (now.joints[i] - joints[i]) * share;
        return joints;
    }

private:
    struct Told {
        double seconds;
        std::vector<double> joints;
    };
    std::vector<Told> told_;
};

}

bool addSamplesOfTiedArm(const fs::path& recording, const Arm& arm, std::string& error) {
    const double kSamplesPerSecond = 100;
    std::optional<int> tied;
    std::map<int, std::string> nameOf;
    std::vector<std::string> kept;
    ToldInPictures told;
    bool isLed = false, isMadeByOthers = false;
    int placesBeforeItIsLed = 0;
    std::ifstream in(recording, std::ios::binary);
    for (std::string line; std::getline(in, line);) {
        if (!isLineOfSamples(line)) kept.push_back(line);
        std::optional<WorldLine> ofWorld = worldLineFrom(line);
        if (!ofWorld) continue;
        if (ofWorld->kind == "tied") tied = ofWorld->part;
        if (ofWorld->kind == "arm") nameOf[ofWorld->part] = ofWorld->rest();
        if (ofWorld->part != tied) continue;
        if (ofWorld->kind == "told") {
            placesBeforeItIsLed += !isLed;
            told.add(ofWorld->step, numbersIn(ofWorld->words));
        }
        if (ofWorld->kind != "made_by") continue;
        const std::string maker = ofWorld->rest();
        const bool standsStill = !isLed && maker == wordFor(MadeBy::Nothing);
        if (standsStill) {
            kept.pop_back();
            continue;
        }
        isLed = true;
        isMadeByOthers = isMadeByOthers || !isMadeByHandOrSliders(maker);
    }
    const bool movedBeforeItWasLed = placesBeforeItIsLed > 1;
    if (!isLed || isMadeByOthers || movedBeforeItWasLed) return true;
    const std::shared_ptr<const RecordedMoves> moves = RecordedMoves::ofArmIn(recording.string(), nameOf[*tied]);
    if (!moves) return true;

    const fs::path written = recording.parent_path() / ("." + recording.stem().string() + ".samples");
    std::ofstream out(written, std::ios::binary);
    out << "# so101-angles v1\n" << kSamplesAreMadeHere << " what its arm was told, not measured on the real one\n" << lineOfJointZeros(arm);
    const double beganAt = static_cast<double>(std::time(nullptr)) - moves->seconds();
    const long count = std::lround(moves->seconds() * kSamplesPerSecond);
    for (long i = 0; i <= count; ++i) {
        const double at = i / kSamplesPerSecond;
        const std::vector<double> joints = told.jointsAt(at);
        char text[64];
        std::snprintf(text, sizeof text, "%ld %.6f", i, beganAt + at);
        out << text;
        for (int k = 0; k < kJointCount; ++k) {
            std::snprintf(text, sizeof text, " %.5f", std::clamp(poseValueFor(arm, k, joints), arm.lowestTold[k], arm.highestTold[k]));
            out << text;
        }
        out << " 0.000\n";
    }
    for (const std::string& line : kept) out << line << "\n";
    out.close();
    std::error_code failed;
    if (!out.fail()) fs::rename(written, recording, failed);
    if (!out.fail() && !failed) return true;
    fs::remove(written, failed);
    error = "the moves for the real arm could not be added to it";
    return false;
}
