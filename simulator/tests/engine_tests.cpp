// Every engine of the path tracer held against the same exact answers and against the reference: the rays it finds, the light
// in scenes that can be worked out by hand, and whole pictures that may differ from the reference by their noise and nothing else.
//
// An engine only has to answer rays and to take pictures. A new one is one more entry in engines().

#include "pathtracer_testing.h"
#include "engine_tests.h"
#include "pathtracer/metal_exposure.h"

namespace {

using Pictures = std::vector<Picture>;

const int kSeeds = 8;

struct Candidate {
    std::string name;
    // Whether it finds a triangle for every ray through the seam between two. The ray tracing hardware lets 3 in 1000 rays aimed exactly at an edge
    // slip through (M5 Pro, macOS 26.5), and none of a million at corners or anywhere else.
    bool tight = true;
    // For every ray the nearest thing before `hit.away`, if there is one, and whether anything is nearer than that. Empty if the engine does
    // not answer single rays.
    std::function<std::vector<World::Hit>(const World&, const std::vector<Ray>&)> nearest;
    std::function<std::vector<char>(const World&, const std::vector<Ray>&, const std::vector<float>&)> blocked;
    // Exactly settings.samples in every pixel, without a denoiser: the light itself.
    std::function<Picture(const std::shared_ptr<const World>&, const View&, const Settings&)> picture;
};

Picture byReference(const std::shared_ptr<const World>& world, const View& view, const Settings& settings) {
    Exposure exposure(world, view, settings);
    while (exposure.expose(64)) {}
    return exposure.picture();
}

Candidate reference() {
    Candidate cpu;
    cpu.name = "cpu";
    cpu.nearest = [](const World& world, const std::vector<Ray>& rays) {
        std::vector<World::Hit> hits(rays.size());
        inParallel(static_cast<int>(rays.size() / 1024) + 1, kThreads, [&](int part) {
            for (size_t i = part * size_t(1024); i < std::min(rays.size(), (part + 1) * size_t(1024)); ++i) world.nearest(rays[i], hits[i]);
        });
        return hits;
    };
    cpu.blocked = [](const World& world, const std::vector<Ray>& rays, const std::vector<float>& distances) {
        std::vector<char> hidden(rays.size());
        for (size_t i = 0; i < rays.size(); ++i) hidden[i] = world.blocked(rays[i], distances[i]);
        return hidden;
    };
    cpu.picture = byReference;
    return cpu;
}

// The graphics chip. It says of single rays what they hit, and whether they hit anything at all, however far away.
Candidate onTheChip() {
    Candidate metal;
    metal.name = "metal", metal.tight = false;
    metal.nearest = [](const World& world, const std::vector<Ray>& rays) {
        std::vector<World::Hit> hits;
        for (const MetalExposure::RayHit& answer : MetalExposure::intersect(world, rays)) hits.push_back(answer.hit);
        return hits;
    };
    metal.picture = [](const std::shared_ptr<const World>& world, const View& view, Settings settings) {
        settings.raw = true;  // the light itself: what the filter makes of it is a matter of taste
        MetalExposure exposure(world, view, settings);
        while (exposure.expose(64)) {}
        CHECK_MSG(exposure.lost() == 0, number(exposure.lost()) + " samples were not a number");
        CHECK_MSG(exposure.failure().empty(), exposure.failure());
        return exposure.picture();
    };
    return metal;
}

// Engines with a known mistake, to see that the tests below notice it. Asked for with --broken.
std::vector<Candidate> brokenEngines() {
    std::vector<Candidate> all;
    auto add = [&](const char* name) -> Candidate& {
        all.push_back(reference());
        all.back().name = name;
        return all.back();
    };
    add("1% too bright").picture = [](const auto& world, const View& view, const Settings& settings) {
        Picture picture = byReference(world, view, settings);
        for (float3& light : picture.light) light *= 1.01f;
        return picture;
    };
    add("at most 6 surfaces").picture = [](const auto& world, const View& view, Settings settings) {
        settings.mostBounces = std::min(settings.mostBounces, 6);
        return byReference(world, view, settings);
    };
    add("samples cut off at 4").picture = [](const auto& world, const View& view, Settings settings) {
        const int samples = settings.samples;
        const uint32_t seed = settings.seed;
        settings.samples = 1;
        Picture sum;
        for (int i = 0; i < samples; ++i) {
            settings.seed = seed * 100003 + i;
            Picture one = byReference(world, view, settings);
            for (float3& light : one.light) light = simd::min(light, vec3(4));
            if (!i) sum = one;
            else for (size_t k = 0; k < one.light.size(); ++k) sum.light[k] += one.light[k];
        }
        for (float3& light : sum.light) light /= static_cast<float>(samples);
        return sum;
    };
    add("things a millimetre to the side").nearest = [](const World& world, std::vector<Ray> rays) {
        for (Ray& ray : rays) ray.origin.x += 1e-3f;
        return reference().nearest(world, rays);
    };
    add("one ray in 20,000 slips through").nearest = [](const World& world, const std::vector<Ray>& rays) {
        std::vector<World::Hit> hits = reference().nearest(world, rays);
        for (size_t i = 12345; i < hits.size(); i += 20000) hits[i] = World::Hit();
        return hits;
    };
    add("the numbers of things mixed up").nearest = [](const World& world, const std::vector<Ray>& rays) {
        std::vector<World::Hit> hits = reference().nearest(world, rays);
        for (World::Hit& hit : hits) if (hit.thing > 0) hit.thing = static_cast<int>(world.thingCount()) - hit.thing;
        return hits;
    };
    add("the same noise from every seed").picture = [](const auto& world, const View& view, Settings settings) {
        settings.seed = 1;
        return byReference(world, view, settings);
    };
    return all;
}

// ---- Rays --------------------------------------------------------------------------------------------------------------

// Asks every triangle there is, for the ray itself and for a few beside it. At an edge, rounding decides which side a ray passes, and an engine
// may round in its own way. So its answer is wrong only if no ray within a few millionths of the scene's size would have it.
void compareRays(const Candidate& engine, const World& world, const std::vector<Ray>& rays, float size, const std::string& where) {
    const std::vector<World::Hit> hits = engine.nearest(world, rays);
    if (hits.size() != rays.size()) {
        CHECK_MSG(false, where + "answered " + number(hits.size()) + " of " + number(rays.size()) + " rays");
        return;
    }
    std::vector<float> before(rays.size()), past(rays.size());
    std::vector<char> any(rays.size());
    std::vector<char> open(rays.size(), 1);  // whether the two questions about blocked() have a clear answer
    std::atomic<int> wrong{0}, found{0}, atEdges{0};
    std::string first;
    std::mutex mutex;
    inParallel(static_cast<int>(rays.size() / 256) + 1, kThreads, [&](int part) {
        for (size_t i = part * size_t(256); i < std::min(rays.size(), (part + 1) * size_t(256)); ++i) {
            const float length = simd::length(rays[i].direction), near = 4e-5f * size;
            const World::Hit& hit = hits[i];
            // Whether the thing it names has a surface where it says.
            auto isThere = [&](Ray ray) {
                if (hit.thing < 0 || hit.thing >= static_cast<int>(world.thingCount())) return false;
                const Placement& placement = world.placement(hit.thing);
                World::Hit named;
                named.away = hit.away + near / length;
                ray.origin = moved(placement.toLocal, ray.origin), ray.direction = turned(placement.toLocal, ray.direction);
                return world.shapes()[world.shapeOf(hit.thing)]->nearestOfAll(ray, named);
            };
            auto agrees = [&](const Ray& ray) {
                World::Hit all;
                world.nearestOfAll(ray, all);
                if (std::min(all.away, hit.away) * length < near) return true;  // it starts on a triangle; surfaces keep clear of that by themselves
                if (all.thing < 0 || hit.thing < 0) return all.thing < 0 && hit.thing < 0;
                return std::fabs(all.away - hit.away) * length < near && (all.thing == hit.thing || isThere(ray));  // things that touch may change places
            };
            World::Hit all;
            world.nearestOfAll(rays[i], all);
            found += any[i] = all.thing >= 0;
            bool right = agrees(rays[i]);
            Dice dice(i + 1);
            for (int k = 0; k < 24 && !right; ++k) {
                Ray beside = rays[i];
                beside.origin += dice.direction() * size * 3e-6f, beside.direction += dice.direction() * length * 3e-6f;
                if (agrees(beside)) right = true, ++atEdges;
            }
            if (!right) {
                ++wrong;
                const std::lock_guard<std::mutex> lock(mutex);
                if (first.empty()) first = "ray " + number(i) + " finds thing " + number(hit.thing) + " at " + number(hit.away) + ", there is " + number(all.thing) + " at " + number(all.away);
            }
            // Shadow rays: nothing just before the nearest hit, something just past it.
            const float room = std::max(near / length, 1e-4f * all.away);
            open[i] = all.thing < 0 || all.away > 2 * room;
            before[i] = all.thing < 0 ? 1e6f : all.away - room, past[i] = all.thing < 0 ? 1e6f : all.away + room;
        }
    });
    const int most = engine.tight ? 0 : static_cast<int>(rays.size() / 200);  // nearly all of these rays are aimed at edges
    CHECK_MSG(wrong <= most, where + number(wrong) + " of " + number(rays.size()) + " rays are wrong, " + number(atEdges) + " more are matters of rounding; " + first);
    CHECK_MSG(atEdges <= static_cast<int>(rays.size() / (engine.tight ? 50 : 12)) + 1, where + number(atEdges) + " rays right only for a ray beside them");
    CHECK_MSG(found > static_cast<int>(rays.size()) / 20, where + "only " + number(found) + " rays hit anything");
    if (!engine.blocked) return;
    const std::vector<char> early = engine.blocked(world, rays, before), late = engine.blocked(world, rays, past);
    int differ = 0;
    for (size_t i = 0; i < rays.size(); ++i) {
        if (!open[i] || (!early[i] && (late[i] != 0) == (any[i] != 0))) continue;
        Dice dice(i + 7);  // does a ray beside it say the same?
        bool right = false;
        for (int k = 0; k < 24 && !right; ++k) {
            Ray beside = rays[i];
            beside.origin += dice.direction() * size * 3e-6f, beside.direction += dice.direction() * simd::length(rays[i].direction) * 3e-6f;
            right = world.blockedByAny(beside, before[i]) == (early[i] != 0) && world.blockedByAny(beside, past[i]) == (late[i] != 0);
        }
        differ += !right;
    }
    CHECK_MSG(differ == 0, where + number(differ) + " shadow rays are wrong");
}

void testRays(const Candidate& engine, const std::string& meshes) {
    if (!engine.nearest) return;
    const std::string who = engine.name + ": ";
    auto alone = [](const std::shared_ptr<const Shape>& shape) {
        World world;
        world.place(world.add(shape), Mat4(), {vec3(0.5f), vec3(0), 0.5f, 0, kPlain});
        world.finish();
        return world;
    };
    auto tricky = [](const Shape& shape, int count, uint64_t seed) {
        Dice dice(seed);
        std::vector<Ray> rays;
        for (int i = 0; i < count; ++i) {
            rays.push_back(trickyRay(shape, dice));
            rays.back().direction = simd::normalize(rays.back().direction);
        }
        return rays;
    };
    test(who + "rays find what asking every triangle finds", [&] {
        Soup twice, grid;
        Dice dice(5);
        for (int i = 0; i < 200; ++i) {
            const float3 a = dice.inBox(1), b = dice.inBox(1), c = dice.inBox(1);
            twice.triangle(a, b, c), twice.triangle(c, b, a);
        }
        for (int i = 0; i < 20; ++i) for (int j = 0; j < 20; ++j) grid.quad(vec3(i, j, 0), vec3(i + 1, j, 0), vec3(i + 1, j + 1, 0), vec3(i, j + 1, 0));
        const struct {
            const char* name;
            std::shared_ptr<const Shape> shape;
            float size;
        } shapes[] = {{"small triangles: ", randomSoup(3000, 1, 1, 0.08f).shape(), 1}, {"big triangles that cut each other: ", randomSoup(300, 2, 1, 1).shape(), 2},
                      {"a ball: ", ball(1, 24).shape(), 1}, {"every triangle twice: ", twice.shape(), 1}, {"a flat grid: ", grid.shape(), 20}, {"tiny: ", ball(1e-3f, 24).shape(), 1e-3f}};
        for (const auto& s : shapes) compareRays(engine, alone(s.shape), tricky(*s.shape, 60000, 41), s.size, s.name);
        for (const char* name : {"upper_arm_so101_v1", "sts3215_03a_v1", "moving_jaw_so101_v1"}) {
            if (meshes.empty()) break;
            Mesh mesh;
            std::string error;
            CHECK_MSG(loadStl(meshes + "/" + name + ".stl", mesh, error), error);
            std::vector<uint32_t> indices(mesh.vertices.size() / 6);
            for (size_t i = 0; i < indices.size(); ++i) indices[i] = static_cast<uint32_t>(i);
            const auto shape = std::make_shared<Shape>(mesh.vertices, 6, indices);
            compareRays(engine, alone(shape), tricky(*shape, 10000, 42), brightest(simd::max(abs(shape->box().low), abs(shape->box().high))), std::string(name) + ": ");
        }
    });
    test(who + "rays find the right thing among many, turned and moved", [&] {
        World world;
        const int round = world.add(ball(0.2f, 6).shape()), soup = world.add(randomSoup(60, 8, 0.2f, 0.16f).shape());
        Dice dice(9);
        for (int i = 0; i < 80; ++i) {
            const Mat4 where = translation({dice.between(-1, 1), dice.between(-1, 1), dice.between(-1, 1)}) *
                               rotationAboutAxis({dice.next() - 0.5, dice.next() - 0.5, dice.next() + 0.1}, dice.next() * kTurn);
            world.place(i % 2 ? round : soup, where, {vec3(0.5f), vec3(0), 0.5f, 0, kPlain});
        }
        world.finish();
        std::vector<Ray> rays;
        for (int i = 0; i < 40000; ++i) rays.push_back({dice.inBox(1.2f), i % 3 ? dice.direction() : i % 2 ? vec3(0, 0, -1) : vec3(1, 0, 0)});
        compareRays(engine, world, rays, 1, "");
    });
    test(who + "no ray gets out of a closed ball", [&] {
        const auto shape = ball(1, 40).shape();
        const World world = alone(shape);
        Dice dice(700);
        std::vector<Ray> rays;
        for (int i = 0; i < 1000000; ++i) {
            const float3 from = dice.inBox(0.5f);
            const size_t t = 3 * static_cast<size_t>(dice.next() * shape->triangleCount());
            const float3 a = shape->corners()[shape->indices()[t]].position, b = shape->corners()[shape->indices()[t + 1]].position;
            const float3 to = i % 4 == 0 ? a : i % 4 == 1 ? (a + b) * 0.5f : i % 4 == 2 ? a + (b - a) * static_cast<float>(dice.next()) : from + dice.direction();
            rays.push_back({from, simd::normalize(to - from)});
        }
        int escaped = 0, atEdges = 0;
        const std::vector<World::Hit> hits = engine.nearest(world, rays);
        for (size_t i = 0; i < hits.size(); ++i) (i % 4 == 1 || i % 4 == 2 ? atEdges : escaped) += hits[i].thing < 0;
        CHECK_MSG(hits.size() == rays.size() && escaped == 0, number(escaped) + " of 500000 rays got out");
        CHECK_MSG(atEdges <= (engine.tight ? 0 : 5000), number(atEdges) + " of 500000 rays aimed at edges got out");
    });
}

// ---- Light that is known -------------------------------------------------------------------------------------------------

// The same picture from several seeds. How far they are apart, pixel by pixel, says how sure their average is.
struct Known {
    double mean, error, worst;  // `worst`: how far off the worst pixel is from `wanted`, beyond what chance explains
};

Pictures severalOf(const Candidate& engine, const std::shared_ptr<const World>& world, const View& view, int samples, int mostBounces, uint32_t firstSeed = 1) {
    Pictures pictures;
    for (int k = 0; k < kSeeds; ++k) {
        Settings settings = fewThreads();
        settings.samples = std::max(samples / kSeeds, 1), settings.mostBounces = mostBounces, settings.seed = firstSeed + k;
        pictures.push_back(engine.picture(world, view, settings));
    }
    return pictures;
}

Known knownFrom(const Pictures& pictures, double wanted, int colour = 1) {
    const size_t pixels = pictures[0].light.size();
    double sum = 0, variance = 0, worst = 0;
    std::vector<double> means(pixels), spreads(pixels);
    for (size_t i = 0; i < pixels; ++i) {
        Tally one;
        for (const Picture& picture : pictures) one.add(picture.light[i][colour]);
        means[i] = one.mean(), spreads[i] = one.error() * one.error();
        sum += means[i], variance += spreads[i];
    }
    // One pixel's spread from eight numbers is a poor guess, so the worst pixel is held against the usual spread too.
    for (size_t i = 0; i < pixels; ++i) worst = std::max(worst, std::fabs(means[i] - wanted) - 6 * std::sqrt(std::max(spreads[i], variance / pixels)));
    return {sum / pixels, std::sqrt(variance) / pixels, worst};
}

void checkKnown(const Candidate& engine, const World& world, const View& view, int samples, int mostBounces, double wanted, double within, double worst, const std::string& where) {
    const Known got = knownFrom(severalOf(engine, std::make_shared<World>(world), view, samples, mostBounces), wanted);
    CHECK_MSG(got.error * 3 <= within, where + "not enough samples: standard error " + number(got.error) + " for a tolerance of " + number(within));
    CHECK_MSG(std::fabs(got.mean - wanted) <= within + kSure * got.error, where + "got " + number(got.mean) + " +- " + number(got.error) + ", wanted " + number(wanted) + " within " + number(within));
    if (worst > 0) CHECK_MSG(got.worst < worst, where + "one pixel is off by " + number(got.worst));
}

void testKnownLight(const Candidate& engine) {
    const std::string who = engine.name + ": ";
    const double matte = 0.5 / 3.14159265;  // what a grey of a half sends back
    test(who + "white things disappear in an even room", [&] {
        const struct {
            const char* name;
            float rough;
            int metal;
        } looks[] = {{"plastic 0.5", 0.5f, 0}, {"plastic 0.1", 0.1f, 0}, {"metal 0.1", 0.1f, 1}, {"metal 0.42", 0.42f, 1}, {"metal 1", 1, 1}};
        for (const auto& look : looks) {
            World world;
            evenRoom(world, 1);
            world.place(world.add(ball(1, 60, 0, true).shape()), Mat4(), {vec3(1), vec3(0), look.rough, static_cast<float>(look.metal), kPlain});
            world.finish();
            checkKnown(engine, world, viewOf({0, -6, 0}, {0, 0, 0}, 0.36, 40, 40), 400, 24, 1, 0.006, 0.05, std::string(look.name) + ": ");
        }
        World hollow;
        evenRoom(hollow, 1);
        hollow.place(hollow.add(ball(1, 60, 0.1, true, true).shape()), Mat4(), {vec3(1), vec3(0), 0.5f, 0, kPlain});
        hollow.finish();
        // Not all of it: the path ends after 24 surfaces. The reference says how much that is.
        const View inside = viewOf({0, 0, 0}, {0.3, 1, -0.4}, 1.2, 24, 24);
        const Known usual = knownFrom(severalOf(reference(), std::make_shared<World>(hollow), inside, 2000, 24, 900), 1);
        checkKnown(engine, hollow, inside, 1600, 24, usual.mean, 0.006, 0, "from inside a hollow ball: ");
    });
    test(who + "a softbox on a matte floor, and its shadow", [&] {
        auto floor = [&](Vec3 radiance) {
            World world;
            floorOf(world, 0.5f);
            world.room.boxes[world.room.boxCount++] = makeSoftbox({0, 0, 1}, {0.5, 0, 0}, {0, 0.3, 0}, radiance, 0, 0.3);
            return world;
        };
        const std::pair<Vec3, double> open[] = {{{0, 0, 0}, 0.4911567}, {{0.8, 0.2, 0}, 0.2282874}, {{4, 0, 0}, 0.0021653}};
        for (const auto& [at, light] : open) {
            World world = floor({1, 1, 1});
            world.finish();
            checkKnown(engine, world, pointView(at, at + Vec3{0.3, -0.2, 0.5}), 20000, 1, matte * light, 0.004 * matte * light, 0, "open floor at " + number(at.x) + ": ");
        }
        World bright = floor({1e4, 1e4, 1e4});
        bright.finish();
        checkKnown(engine, bright, viewOf({0.3, -0.2, 0.5}, {0, 0, 0}, 0.0005, 16, 16), 4000, 1, 1e4 * matte * 0.4911567, 1e4 * matte * 0.4911567 * 0.005, 0, "ten thousand times as bright: ");
        const std::pair<float, std::vector<std::pair<double, double>>> sheets[] = {
            {0.4f, {{-0.4, 0}, {-0.2, 0.0623402}, {-0.1, 0.1432000}, {0, 0.2455784}, {0.1, 0.3422521}, {0.2, 0.4063836}, {0.4, 0.4075065}}},
            {0.95f, {{-1, 0.0392621}, {0, 0.2455783}, {1, 0.1290069}}}};
        for (const auto& [height, places] : sheets) {
            World world = floor({1, 1, 1});
            Soup sheet;
            sheet.quad(vec3(-20, -20, height), vec3(0, -20, height), vec3(0, 20, height), vec3(-20, 20, height));
            world.place(world.add(sheet.shape()), Mat4(), {vec3(0.5f), vec3(0), 0.5f, 0, kPlain});
            world.finish();
            for (const auto& [x, light] : places) {
                checkKnown(engine, world, pointView({x, 0, 0}, {x + 0.02, -0.1, 0.2}), 20000, 1, matte * light, 0.0003, 0, "sheet at " + number(height) + ", floor at " + number(x) + ": ");
            }
        }
    });
    test(who + "no light gets into a tiny closed ball", [&] {
        World world;
        floorOf(world, 0.5f);
        world.room.boxes[world.room.boxCount++] = makeSoftbox({0, 0, 2}, {0.5, 0, 0}, {0, 0.3, 0}, {1, 1, 1}, 0, 0.3);
        world.place(world.add(ball(0.002f, 24, 0, false, true).shape()), translation({0, 0, 1}), {vec3(0.5f), vec3(0), 0.5f, 0, kPlain});
        world.finish();
        Settings settings = fewThreads();
        settings.samples = 400, settings.mostBounces = 8;
        double most = 0;
        for (const float3& light : engine.picture(std::make_shared<World>(world), viewOf({0, 0, 1}, {0.001, 0.0005, 0.9992}, 1.2, 32, 32), settings).light) most = std::max<double>(most, light.y);
        CHECK_MSG(most == 0, "light inside: " + number(most));
    });
}

// ---- Light inside plastic -------------------------------------------------------------------------------------------------

// A body turned on a lathe: `outline` goes from the axis below, round the outside, to the axis above, in (distance from the axis, height).
Soup turnedOnLathe(const std::vector<float2>& outline, int around) {
    Soup soup;
    auto at = [&](float2 p, int j) {
        const double turn = kTurn * (j % around) / around;
        return vec3(static_cast<float>(p.x * std::cos(turn)), static_cast<float>(p.x * std::sin(turn)), p.y);
    };
    for (size_t i = 0; i + 1 < outline.size(); ++i) {
        for (int j = 0; j < around; ++j) {
            const float3 a = at(outline[i], j), b = at(outline[i], j + 1), c = at(outline[i + 1], j + 1), d = at(outline[i + 1], j);
            if (outline[i].x > 0) soup.triangle(a, b, d);
            if (outline[i + 1].x > 0) soup.triangle(b, c, d);
        }
    }
    return soup;
}

// Light goes `kStep` on average before it is turned aside. Of each of the three colours another part goes on: all of it, 99% and 90%.
const float kStep = 0.0005f;
const float3 kGoesOn = vec3(1.0f, 0.99f, 0.9f);

Look plasticOf(float3 goesOn, int kind = kPlain) {
    Look look = {vec3(1), vec3(0, 0, 1), 0.5f, 0, kind};
    look.step = kStep, look.goesOn = goesOn;
    return look;
}

void testPlastic(const Candidate& engine) {
    const std::string who = engine.name + ": light through plastic: ";
    const char* colours[] = {"all goes on", "99% goes on", "90% goes on"};
    // The numbers were found by following light through a ball and a plate to the end, by a program that shares nothing with this one, and for
    // something endlessly thick by Chandrasekhar's H function of 1950.
    //
    // Nothing may be gained or lost where nothing is absorbed: kEnergy. Where something is, wander() stops following the light after 4 turns and
    // works out the rest, which is not exact; followed for 200 turns, balls and plates are right within 0.015. Measured with 4, as parts of the
    // light that gets in:
    //     a ball of 10 steps        0.933 comes out for 0.894 (99% goes on, the arm's white), 0.600 for 0.547 (90%: no such plastic is on the arm)
    //     an endless one            0.506 for 0.478 (90%); right at 99%
    //     through a plate of 4      0.192 for 0.209 (99%)
    //     back from a plate of 10   0.522 for 0.497 (90%)
    // The limits are a little wider than that. The ball of 10 steps at 90% would not keep them and is left out.
    const double kEnergy = 0.006, kShortcut = 0.045, kBack = 0.03, kThrough = 0.02;
    // What a body in an even room sends back is the coat's part, and of the rest what finds its way out again. The coat's part, with whatever
    // of the picture is empty, is known from the same body when nothing goes on inside, but for the little that flies straight through.
    auto comesOut = [&](const Soup& body, const View& view, int kind, int samples, double straight, const double (&wanted)[3], double energy, const std::string& where) {
        Pictures taken[2];
        const auto shape = body.shape();
        CHECK_MSG(shape->closed(), where + "the body is not closed");
        for (int black = 0; black < 2; ++black) {
            auto world = std::make_shared<World>();
            evenRoom(*world, 1);
            world->place(world->add(shape), Mat4(), plasticOf(black ? vec3(0.0f) : kGoesOn, kind));
            world->finish();
            taken[black] = severalOf(engine, world, view, samples, 200, 1 + 100 * black);
        }
        const Known none = knownFrom(taken[1], 0);
        const double coat = (none.mean - straight) / (1 - straight);
        CHECK_MSG(coat > 0.02 && coat < 0.8, where + "the coat and the empty part come to " + number(coat));
        for (int c = 0; c < 3; ++c) {
            if (wanted[c] < 0) continue;
            const Known got = knownFrom(taken[0], 1, c);
            const double out = (got.mean - coat) / (1 - coat), error = std::hypot(got.error, none.error) / (1 - coat);
            const double within = c == 0 ? energy : kShortcut;
            CHECK_MSG(error * 3 <= within, where + colours[c] + ": not enough samples: standard error " + number(error));
            CHECK_MSG(std::fabs(out - wanted[c]) <= within + kSure * error, where + colours[c] + ": " + number(out) + " +- " + number(error) + " comes out again, not " + number(wanted[c]));
            if (c == 0) CHECK_MSG(got.worst < 0.05, where + "one pixel is off by " + number(got.worst));
        }
    };
    test(who + "a body in an even room keeps what it absorbs and nothing else", [&] {
        const double ballOf2[] = {1, 0.9739, 0.7817}, ballOf10[] = {1, 0.8942, -1}, thick[] = {1, 0.7946, 0.4780}, lossless[] = {1, -1, -1};
        auto flies = [](double radius) { return 2 / square(2 * radius) * (1 - std::exp(-2 * radius) * (1 + 2 * radius)); };
        auto from = [&](double radius) { return viewOf(Vec3{0, -6, 1} * radius, {0, 0, 0}, 0.36, 32, 32); };
        comesOut(ball(2 * kStep, 60, 0, true), from(2 * kStep), kPlain, 800, flies(2), ballOf2, kEnergy, "a ball of 2 steps: ");
        comesOut(ball(10 * kStep, 60, 0, true), from(10 * kStep), kPlain, 800, flies(10), ballOf10, kEnergy, "a ball of 10 steps: ");
        comesOut(ball(400 * kStep, 60, 0, true), from(400 * kStep), kPlain, 800, 0, thick, kEnergy, "a ball of 400 steps: ");
        // The energy alone, in shapes of the kind the arm is made of: a cup with a wall of 6 steps, which light leaves and enters many times.
        const float wall = 6 * kStep, r = 0.02f, h = 0.03f;
        const Soup cup = turnedOnLathe({vec2(0, 0), vec2(r, 0), vec2(r, h), vec2(r - wall, h), vec2(r - wall, wall), vec2(0, wall)}, 96);
        comesOut(cup, viewOf({0.02, -0.1, 0.11}, {0, 0, 0.015}, 0.5, 32, 32), kPlain, 1600, 0, lossless, kEnergy, "a cup: ");
        comesOut(cup, viewOf({0.02, -0.1, 0.11}, {0, 0, 0.015}, 0.5, 32, 32), kPrinted, 1600, 0, lossless, kEnergy, "a cup with print lines: ");
    });
    test(who + "as much goes through a plate as should", [&] {
        // A lamp as wide as the sky above a plate, and nothing below it. What is seen from below has come through.
        const struct {
            float steps;
            double back[3], through[3];
        } plates[] = {{1, {0.4462, 0.4356, 0.3524}, {0.5538, 0.5447, 0.4751}}, {4, {0.7534, 0.7093, 0.4732}, {0.2466, 0.2172, 0.0909}}, {10, {0.8829, 0.7850, 0.4777}, {0.1171, 0.0666, 0.0039}}};
        for (const auto& plate : plates) {
            const float thick = plate.steps * kStep, half = 0.15f;
            Soup soup;
            const float3 low[4] = {vec3(-half, -half, -thick), vec3(half, -half, -thick), vec3(half, half, -thick), vec3(-half, half, -thick)};
            float3 high[4];
            for (int i = 0; i < 4; ++i) high[i] = low[i] + vec3(0, 0, thick);
            soup.quad(high[0], high[1], high[2], high[3]), soup.quad(low[3], low[2], low[1], low[0]);
            for (int i = 0; i < 4; ++i) soup.quad(low[i], low[(i + 1) % 4], high[(i + 1) % 4], high[i]);
            const auto shape = soup.shape();
            CHECK_MSG(shape->closed(), "the plate is not closed");
            double together = 0;  // of what comes back and what goes through, where nothing is absorbed
            for (bool below : {false, true}) {
                const Vec3 at = {0, 0, below ? -thick : 0.0}, from = at + Vec3{0.02, -0.03, below ? -0.08 : 0.08};
                double coat = 0;
                {
                    World world;  // the coat's part from this side, in an even room with a plate so thick that nothing comes out
                    evenRoom(world, 1);
                    world.place(world.add(ball(0.05f, 60, 0, true).shape()), translation({0, 0, -0.05}), plasticOf(vec3(0.0f)));
                    world.finish();
                    coat = knownFrom(severalOf(engine, std::make_shared<World>(world), pointView({0, 0, 0}, {0.02, -0.03, 0.08}), 20000, 1), 0).mean;
                }
                World world;
                evenRoom(world, 0);
                world.room.boxes[world.room.boxCount++] = makeSoftbox({0, 0, 0.2}, {40, 0, 0}, {0, 40, 0}, {1, 1, 1}, 0, 0.3);
                world.place(world.add(shape), Mat4(), plasticOf(kGoesOn));
                world.finish();
                const Pictures taken = severalOf(engine, std::make_shared<World>(world), pointView(at, from), 20000, 8);
                for (int c = 0; c < 3; ++c) {
                    const Known got = knownFrom(taken, 0, c);
                    const double wanted = below ? (1 - coat) * plate.through[c] : coat + (1 - coat) * plate.back[c];
                    const double within = below ? kThrough : kBack;
                    if (c == 0) together += got.mean;
                    CHECK_MSG(got.error * 3 <= kEnergy, "not enough samples: standard error " + number(got.error));
                    CHECK_MSG(std::fabs(got.mean - wanted) <= within + kSure * got.error, number(plate.steps) + " steps thick, " + (below ? "through it, " : "from above, ") + colours[c] + ": got " + number(got.mean) +
                              " +- " + number(got.error) + ", wanted " + number(wanted));
                }
            }
            CHECK_MSG(std::fabs(together - 1) < kEnergy, number(plate.steps) + " steps thick: " + number(together) + " of the light comes back or goes through");
        }
    });
    test(who + "a thick piece is as bright as its colour says", [&] {
        for (float colour : {0.8f, 0.5f, 0.2f}) {  // with 4 turns 0.5 comes out as 0.531; the others are right within 0.025
            const double wanted[] = {colour, -1, -1};
            const Soup body = ball(400 * kStep, 60, 0, true);
            const View view = viewOf(Vec3{0, -6, 1} * (400 * kStep), {0, 0, 0}, 0.36, 32, 32);
            Pictures taken[2];
            for (int black = 0; black < 2; ++black) {
                auto world = std::make_shared<World>();
                evenRoom(*world, 1);
                Look look = plasticOf(black ? vec3(0.0f) : goesOnFor(vec3(colour)));
                look.color = vec3(colour);
                world->place(world->add(body.shape()), Mat4(), look);
                world->finish();
                taken[black] = severalOf(engine, world, view, 800, 24, 1 + 100 * black);
            }
            const Known got = knownFrom(taken[0], 1), none = knownFrom(taken[1], 0);
            const double out = (got.mean - none.mean) / (1 - none.mean);
            CHECK_MSG(std::fabs(out - wanted[0]) <= 0.035 + kSure * got.error, "a colour of " + number(colour) + " comes out as " + number(out));
        }
    });
}

// ---- Against the reference -------------------------------------------------------------------------------------------------

// Two engines take the same picture from different seeds. In every tile of 8 x 8 pixels the difference is held against the noise of both, and
// over the whole picture as well, where a small error everywhere shows.
void comparePictures(const Pictures& a, const Pictures& b, const View& view, const std::string& where) {
    double difference = 0, variance = 0, light = 0, squares = 0;
    int tiles = 0, far = 0;
    std::string which;
    for (int y = 0; y + 8 <= view.height; y += 8) {
        for (int x = 0; x + 8 <= view.width; x += 8) {
            double off = 0, spread = 0, bright = 0;
            for (int i = 0; i < 64; ++i) {
                const size_t at = static_cast<size_t>(y + i / 8) * view.width + x + i % 8;
                Tally one, two;
                for (const Picture& p : a) one.add(luminance(p.light[at]));
                for (const Picture& p : b) two.add(luminance(p.light[at]));
                off += one.mean() - two.mean(), spread += square(one.error()) + square(two.error()), bright += two.mean();
            }
            const double z = off / std::sqrt(std::max(spread, 1e-30));
            // Bright, rare samples make the spread a poor guess in single tiles, so there a hundredth of the light is let pass.
            if (std::fabs(off) > 0.01 * bright + kSure * std::sqrt(spread)) {
                ++far;
                if (which.empty()) which = " (first at " + number(x) + ", " + number(y) + ": " + number(100 * off / bright) + "%)";
            }
            squares += z * z, ++tiles, difference += off, variance += spread, light += bright;
        }
    }
    const double off = difference / light, error = std::sqrt(variance) / light;
    CHECK_MSG(error < 0.001, where + "not enough samples: the whole picture is only known to " + number(100 * error) + "%");
    CHECK_MSG(std::fabs(off) < 0.002 + kSure * error, where + "the picture is " + number(100 * off) + " +- " + number(100 * error) + "% brighter");
    CHECK_MSG(far == 0, where + number(far) + " of " + number(tiles) + " tiles differ by more than their noise" + which);
    CHECK_MSG(squares / tiles < 1.5 && squares / tiles > 0.6, where + "the differences are " + number(std::sqrt(squares / tiles)) + " times what the noise explains");
}

void compareEngines(const Candidate& engine, const Candidate& other, const std::shared_ptr<const World>& world, const View& view, int samples, const std::string& where) {
    comparePictures(severalOf(engine, world, view, samples, 24, 1), severalOf(other, world, view, samples, 24, 1001), view, where);
}

void testAgainstReference(const Candidate& engine) {
    const std::string who = engine.name + ": ";
    test(who + "another seed gives other noise", [&] {
        const auto world = smallStudio();
        Settings settings = fewThreads();
        settings.samples = 16, settings.seed = 1;
        const View view = viewOf({0.1, -0.9, 0.45}, {0, 0, 0.09}, 0.6, 96, 64);
        const Picture one = engine.picture(world, view, settings), again = engine.picture(world, view, settings);
        settings.seed = 2;
        const Picture other = engine.picture(world, view, settings);
        int same = 0, differ = 0;
        for (size_t i = 0; i < one.light.size(); ++i) same += simd::all(one.light[i] == other.light[i]), differ += !simd::all(one.light[i] == again.light[i]);
        CHECK_MSG(same < static_cast<int>(one.light.size()) / 50, number(same) + " pixels are the same");
        CHECK_MSG(differ == 0, number(differ) + " pixels differ between two runs with the same seed");
    });
    test(who + "the same picture as the reference, but for the noise", [&] {
        compareEngines(engine, reference(), smallStudio(), viewOf({0.1, -0.9, 0.45}, {0, 0, 0.09}, 0.6, 96, 64), 2048, "balls of plastic and metal, a cup, a softbox: ");
    });
    test(who + "several lamps together give as much light as each of them alone", [&] {
        // Not every surface asks every lamp. Whichever it picks, and however often: the light has to come out the same. There is one lamp for each
        // case that is hard to pick right: large and near, small and bright, faint, and one behind the things, which few surfaces see.
        const Softbox lamps[] = {softboxAt({0.8, -0.3, 1.0}, 0.25, 0.2, {30, 30, 30}, 0.8, 0.2), softboxAt({-0.5, -0.6, 0.5}, 0.03, 0.03, {900, 800, 700}, 0, 0.3),
                                 softboxAt({0, -1.2, 0.3}, 0.3, 0.2, {1, 1, 2}, 0.35, 0.5), softboxAt({0.1, 0.7, 0.35}, 0.1, 0.05, {150, 100, 60}, 0, 0.3)};
        auto lit = [&](int which) {  // -1: by all
            auto world = std::make_shared<World>(*smallStudio());
            world->room.boxCount = 0, world->room.domeLevel = 0;
            for (int i = 0; i < 4; ++i) if (which < 0 || which == i) world->room.boxes[world->room.boxCount++] = lamps[i];
            Look white = plasticOf(vec3(0.99f), kPrinted);
            white.step = 0.005f;
            world->place(world->add(ball(0.06f, 24).shape()), translation({0.05, -0.2, 0.06}), white);
            world->finish();
            return world;
        };
        const View view = viewOf({0.1, -0.9, 0.45}, {0, -0.05, 0.08}, 0.6, 96, 64);
        const Pictures together = severalOf(engine, lit(-1), view, 3072, 24, 1);
        Pictures sum;
        for (int i = 0; i < 4; ++i) {
            const Pictures alone = severalOf(engine, lit(i), view, 3072, 24, 2001 + 100 * i);
            if (!i) sum = alone;
            else for (size_t k = 0; k < sum.size(); ++k) for (size_t p = 0; p < sum[k].light.size(); ++p) sum[k].light[p] += alone[k].light[p];
        }
        comparePictures(together, sum, view, "four lamps: ");
    });
}


// What only the chip can get wrong: it works on many pixels at once, and nobody says in which order.
void testChip() {
    test("metal: the same picture every time, and light wherever the reference has it", [&] {
        const auto world = smallStudio();
        Settings settings = fewThreads();
        settings.samples = 8, settings.seed = 3, settings.raw = true;
        const View view = viewOf({0.1, -0.9, 0.45}, {0, 0, 0.09}, 0.6, 640, 400);
        auto take = [&] {
            MetalExposure exposure(world, view, settings);
            while (exposure.expose(1)) {}  // many small batches: more chances for one to go missing
            return exposure.picture();
        };
        const Picture first = take();
        int other = 0, dark = 0, worst = 0;
        const Picture usual = byReference(world, view, settings);  // which has some black pixels too, where the balls touch the floor
        for (size_t i = 0; i < first.light.size(); ++i) dark += luminance(first.light[i]) <= 0 && luminance(usual.light[i]) > 0;
        const int rounds = 60;
        for (int round = 0; round < rounds; ++round) {
            const Picture again = take();
            int differ = 0;
            for (size_t i = 0; i < first.light.size(); ++i) differ += !simd::all(first.light[i] == again.light[i]);
            other += differ > 0, worst = std::max(worst, differ);
        }
        CHECK_MSG(other == 0, number(other) + " of " + number(rounds) + " pictures are not like the first, one of them in " + number(worst) + " pixels");
        CHECK_MSG(dark == 0, number(dark) + " pixels have lost all their light");
    });
    test("metal: the filter hands out numbers, also for black things in bright light", [&] {
        // A few samples that are far apart have a spread beyond what the filter's textures can hold. Once that became a hole in the picture, as wide
        // as the filter reaches: on the arm with 2 samples for one seed of four, here with a lamp a thousand times as bright for nearly all. This is
        // the light that --trace-linear saves.
        auto world = std::make_shared<World>(*smallStudio());
        for (int i = 0; i < 3; ++i) world->place(world->add(ball(0.1f, 24).shape()), translation({-0.22 + 0.22 * i, -0.22, 0.1}), {vec3(0.017f), vec3(0), 0.54f, 0, kPlain});
        world->room.boxes[0].radiance *= 1000.0f;
        world->finish();
        for (int samples : {1, 2, 4, 8, 16}) {
            long long wrong = 0, dark = 0;
            for (uint32_t seed = 1; seed <= 8; ++seed) {
                Settings settings;
                settings.samples = samples, settings.seed = seed;
                MetalExposure exposure(world, viewOf({0.1, -0.9, 0.45}, {0, -0.05, 0.09}, 0.6, 480, 320), settings);
                while (exposure.expose(16)) {}
                CHECK_MSG(exposure.failure().empty(), exposure.failure());
                for (const float3& light : exposure.picture().light) {
                    wrong += !(std::isfinite(light.x) && std::isfinite(light.y) && std::isfinite(light.z)), dark += simd::reduce_min(light) < 0;
                }
            }
            CHECK_MSG(wrong == 0, number(samples) + " samples: " + number(wrong) + " pixels of 8 pictures are not numbers");
            CHECK_MSG(dark == 0, number(samples) + " samples: " + number(dark) + " pixels of 8 pictures have less light than none");
        }
    });
    test("metal: a stricter setting takes more samples, and the same seed the same picture", [&] {
        // As the button takes it, with the filter, which asks for more samples where it cannot help. Once there was no room for all it asked for.
        const auto world = smallStudio();
        const View view = viewOf({0.1, -0.5, 0.25}, {0, 0, 0.09}, 0.6, 320, 200);
        double before = 0;
        for (float noise : {2.0f, 1.0f, 0.5f, 0.35f}) {
            Settings settings;
            settings.seed = 3, settings.noise = noise;
            std::vector<unsigned char> first;
            for (int round = 0; round < 3; ++round) {
                MetalExposure exposure(world, view, settings);
                while (exposure.expose(16)) {}
                const std::vector<unsigned char> print = exposure.print();
                if (round) {
                    int differ = 0;
                    for (size_t i = 0; i < print.size(); ++i) differ += print[i] != first[i];
                    CHECK_MSG(differ == 0, "noise " + number(noise) + ": " + number(differ) + " of " + number(print.size()) + " values are others the next time");
                    continue;
                }
                first = print;
                CHECK_MSG(exposure.samplesPerPixel() > 1.2 * before, "noise " + number(noise) + " takes " + number(exposure.samplesPerPixel()) + " samples, the setting before it " + number(before));
                before = exposure.samplesPerPixel();
            }
        }
    });
    test("metal: whether a ray hits anything, and what it hits, go together", [&] {
        const auto world = smallStudio();
        Dice dice(31);
        std::vector<Ray> rays;
        for (int i = 0; i < 200000; ++i) rays.push_back({dice.inBox(0.5f), dice.direction()});
        int differ = 0, hit = 0;
        for (const MetalExposure::RayHit& answer : MetalExposure::intersect(*world, rays)) differ += answer.blocked != (answer.hit.thing >= 0), hit += answer.blocked;
        CHECK_MSG(differ == 0, number(differ) + " rays hit something and nothing");
        CHECK_MSG(hit > 1000 && hit < 199000, number(hit) + " rays hit anything");
    });
    test("metal: with the same random numbers almost the same picture as the reference", [&] {
        const auto world = smallStudio();
        Settings settings = fewThreads();
        settings.samples = 64, settings.seed = 5;
        const View view = viewOf({0.1, -0.9, 0.45}, {0, 0, 0.09}, 0.6, 192, 128);
        const Picture one = onTheChip().picture(world, view, settings), two = byReference(world, view, settings);
        int differ = 0;
        double difference = 0, light = 0;
        for (size_t i = 0; i < one.light.size(); ++i) {
            const double a = luminance(one.light[i]), b = luminance(two.light[i]);
            differ += std::fabs(a - b) > 0.001 * b + 1e-6, difference += a - b, light += b;
        }
        // Rounding sends a path another way now and then, and each such pixel differs; a mistake in the sums would show in all of them.
        CHECK_MSG(differ < static_cast<int>(one.light.size()) / 10, number(100.0 * differ / one.light.size()) + "% of the pixels differ by more than a thousandth");
        CHECK_MSG(std::fabs(difference / light) < 0.001, "the picture is " + number(100 * difference / light) + "% brighter");
    });
}

}

void testEngines(const std::string& meshes, bool broken) {
    std::string why;
    const bool chip = MetalExposure::available(&why);
    std::vector<Candidate> engines = {reference()};
    if (broken) engines = brokenEngines();
    else if (chip) engines.push_back(onTheChip());
    else std::printf("The engine on the graphics chip is NOT tested: %s.\n", why.c_str());
    for (const Candidate& engine : engines) {
        testRays(engine, meshes);
        testKnownLight(engine);
        testPlastic(engine);
        testAgainstReference(engine);
    }
    if (chip && !broken) testChip();
}
