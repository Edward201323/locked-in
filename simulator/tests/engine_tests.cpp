#include "pathtracer_testing.h"
#include "engine_tests.h"
#include "pathtracer/metal_exposure.h"

namespace {

using Pictures = std::vector<Picture>;

const int kSeeds = 8;

struct Candidate {
    std::string name;
    bool noRaySlipsThroughEdges = true;
    std::function<std::vector<World::Hit>(const World&, const std::vector<Ray>&)> nearest;
    std::function<std::vector<char>(const World&, const std::vector<Ray>&, const std::vector<float>&)> blocked;
    std::function<Picture(const std::shared_ptr<const World>&, const View&, const Settings&)> unfilteredPicture;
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
            const size_t end = std::min(rays.size(), (part + 1) * size_t(1024));
            for (size_t i = part * size_t(1024); i < end; ++i) world.nearest(rays[i], hits[i]);
        });
        return hits;
    };
    cpu.blocked = [](const World& world, const std::vector<Ray>& rays, const std::vector<float>& distances) {
        std::vector<char> hidden(rays.size());
        for (size_t i = 0; i < rays.size(); ++i) hidden[i] = world.blocked(rays[i], distances[i]);
        return hidden;
    };
    cpu.unfilteredPicture = byReference;
    return cpu;
}

Candidate onTheChip() {
    Candidate metal;
    metal.name = "metal";
    metal.noRaySlipsThroughEdges = false;
    metal.nearest = [](const World& world, const std::vector<Ray>& rays) {
        std::vector<World::Hit> hits;
        for (const MetalExposure::RayHit& answer : MetalExposure::intersect(world, rays)) hits.push_back(answer.hit);
        return hits;
    };
    metal.unfilteredPicture = [](const std::shared_ptr<const World>& world, const View& view, Settings settings) {
        settings.skipsNoiseFilter = true;
        MetalExposure exposure(world, view, settings);
        while (exposure.expose(64)) {}
        CHECK_MSG(exposure.nonFiniteSamples() == 0, number(exposure.nonFiniteSamples()) + " samples were not a number");
        CHECK_MSG(exposure.failure().empty(), exposure.failure());
        return exposure.picture();
    };
    return metal;
}

std::vector<Candidate> brokenEngines() {
    std::vector<Candidate> all;
    auto add = [&](const char* name) -> Candidate& {
        all.push_back(reference());
        all.back().name = name;
        return all.back();
    };
    add("1% too bright").unfilteredPicture = [](const auto& world, const View& view, const Settings& settings) {
        Picture picture = byReference(world, view, settings);
        for (float3& light : picture.light) light *= 1.01f;
        return picture;
    };
    add("at most 6 surfaces").unfilteredPicture = [](const auto& world, const View& view, Settings settings) {
        settings.mostBounces = std::min(settings.mostBounces, 6);
        return byReference(world, view, settings);
    };
    add("samples cut off at 4").unfilteredPicture = [](const auto& world, const View& view, Settings settings) {
        const int samples = settings.samplesPerPixel;
        const uint32_t seed = settings.seed;
        settings.samplesPerPixel = 1;
        Picture sum;
        for (int i = 0; i < samples; ++i) {
            settings.seed = seed * 100003 + i;
            Picture one = byReference(world, view, settings);
            for (float3& light : one.light) light = simd::min(light, vec3(4));
            if (i == 0) {
                sum = one;
                continue;
            }
            for (size_t k = 0; k < one.light.size(); ++k) sum.light[k] += one.light[k];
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
        for (World::Hit& hit : hits) {
            if (hit.thing > 0) hit.thing = static_cast<int>(world.thingCount()) - hit.thing;
        }
        return hits;
    };
    add("the same noise from every seed").unfilteredPicture = [](const auto& world, const View& view,
                                                                 Settings settings) {
        settings.seed = 1;
        return byReference(world, view, settings);
    };
    return all;
}

bool hitsTheThingItNames(const World& world, const World::Hit& hit, Ray ray, float slack) {
    if (hit.thing < 0 || hit.thing >= static_cast<int>(world.thingCount())) return false;
    const Placement& placement = world.placement(hit.thing);
    World::Hit named;
    named.distance = hit.distance + slack;
    ray.origin = transformPoint(placement.toLocal, ray.origin);
    ray.direction = transformDirection(placement.toLocal, ray.direction);
    return world.shapes()[world.shapeOf(hit.thing)]->nearestByBruteForce(ray, named);
}

bool agreesWithBruteForce(const World& world, const World::Hit& hit, const Ray& ray, float length, float near) {
    World::Hit all;
    world.nearestByBruteForce(ray, all);
    if (std::min(all.distance, hit.distance) * length < near) return true;
    if (all.thing < 0 || hit.thing < 0) return all.thing < 0 && hit.thing < 0;
    const bool isAsFar = std::fabs(all.distance - hit.distance) * length < near;
    return isAsFar && (all.thing == hit.thing || hitsTheThingItNames(world, hit, ray, near / length));
}

struct ExpectedShadows {
    std::vector<char> hitsAnything, isTestable;
    std::vector<float> justBefore, justPast;
};

void compareShadowRays(const Candidate& engine, const World& world, const std::vector<Ray>& rays, float size,
                       const ExpectedShadows& expected, const std::string& where) {
    const std::vector<char> early = engine.blocked(world, rays, expected.justBefore);
    const std::vector<char> late = engine.blocked(world, rays, expected.justPast);
    int differ = 0;
    for (size_t i = 0; i < rays.size(); ++i) {
        if (!expected.isTestable[i] || (!early[i] && (late[i] != 0) == (expected.hitsAnything[i] != 0))) continue;
        const float length = simd::length(rays[i].direction);
        IndependentDice dice(i + 7);
        bool right = false;
        for (int k = 0; k < 24 && !right; ++k) {
            Ray beside = rays[i];
            beside.origin += dice.direction() * size * 3e-6f;
            beside.direction += dice.direction() * length * 3e-6f;
            right = world.blockedByBruteForce(beside, expected.justBefore[i]) == (early[i] != 0) &&
                    world.blockedByBruteForce(beside, expected.justPast[i]) == (late[i] != 0);
        }
        differ += !right;
    }
    CHECK_MSG(differ == 0, where + number(differ) + " shadow rays are wrong");
}

void compareRays(const Candidate& engine, const World& world, const std::vector<Ray>& rays, float size,
                 const std::string& where) {
    const std::vector<World::Hit> hits = engine.nearest(world, rays);
    if (hits.size() != rays.size()) {
        CHECK_MSG(false, where + "answered " + number(hits.size()) + " of " + number(rays.size()) + " rays");
        return;
    }
    ExpectedShadows expected;
    expected.hitsAnything.resize(rays.size());
    expected.isTestable.resize(rays.size());
    expected.justBefore.resize(rays.size());
    expected.justPast.resize(rays.size());
    std::atomic<int> wrong{0}, found{0}, atEdges{0};
    std::string first;
    std::mutex mutex;
    inParallel(static_cast<int>(rays.size() / 256) + 1, kThreads, [&](int part) {
        const size_t end = std::min(rays.size(), (part + 1) * size_t(256));
        for (size_t i = part * size_t(256); i < end; ++i) {
            const float length = simd::length(rays[i].direction), near = 4e-5f * size;
            const World::Hit& hit = hits[i];
            World::Hit all;
            world.nearestByBruteForce(rays[i], all);
            const bool hitsAnything = all.thing >= 0;
            found += hitsAnything;
            bool right = agreesWithBruteForce(world, hit, rays[i], length, near);
            IndependentDice dice(i + 1);
            for (int k = 0; k < 24 && !right; ++k) {
                Ray beside = rays[i];
                beside.origin += dice.direction() * size * 3e-6f;
                beside.direction += dice.direction() * length * 3e-6f;
                right = agreesWithBruteForce(world, hit, beside, length, near);
                if (right) ++atEdges;
            }
            if (!right) {
                ++wrong;
                const std::lock_guard<std::mutex> lock(mutex);
                if (first.empty()) {
                    first = "ray " + number(i) + " finds thing " + number(hit.thing) + " at " + number(hit.distance) +
                            ", there is " + number(all.thing) + " at " + number(all.distance);
                }
            }
            const float room = std::max(near / length, 1e-4f * all.distance);
            expected.hitsAnything[i] = hitsAnything;
            expected.isTestable[i] = !hitsAnything || all.distance > 2 * room;
            expected.justBefore[i] = hitsAnything ? all.distance - room : 1e6f;
            expected.justPast[i] = hitsAnything ? all.distance + room : 1e6f;
        }
    });
    const int most = engine.noRaySlipsThroughEdges ? 0 : static_cast<int>(rays.size() / 200);
    CHECK_MSG(wrong <= most,
              where + number(wrong) + " of " + number(rays.size()) + " rays are wrong, " + number(atEdges) +
              " more are matters of rounding; " + first);
    CHECK_MSG(atEdges <= static_cast<int>(rays.size() / (engine.noRaySlipsThroughEdges ? 50 : 12)) + 1,
              where + number(atEdges) + " rays right only for a ray beside them");
    CHECK_MSG(found > static_cast<int>(rays.size()) / 20, where + "only " + number(found) + " rays hit anything");
    if (engine.blocked) compareShadowRays(engine, world, rays, size, expected, where);
}

void testRays(const Candidate& engine, const std::string& meshes) {
    if (!engine.nearest) return;
    const std::string who = engine.name + ": ";
    auto alone = [](const std::shared_ptr<const Shape>& shape) {
        World world;
        world.place(world.add(shape), Mat4(), kGreyPlastic);
        world.finish();
        return world;
    };
    auto tricky = [](const Shape& shape, int count, uint64_t seed) {
        IndependentDice dice(seed);
        std::vector<Ray> rays;
        for (int i = 0; i < count; ++i) {
            rays.push_back(trickyRay(shape, dice));
            rays.back().direction = simd::normalize(rays.back().direction);
        }
        return rays;
    };
    test(who + "rays find what asking every triangle finds", [&] {
        TriangleSoup twice, grid;
        IndependentDice dice(5);
        for (int i = 0; i < 200; ++i) {
            const float3 a = dice.inBox(1), b = dice.inBox(1), c = dice.inBox(1);
            twice.addTriangle(a, b, c);
            twice.addTriangle(c, b, a);
        }
        for (int i = 0; i < 20; ++i) {
            for (int j = 0; j < 20; ++j) {
                grid.addQuad(vec3(i, j, 0), vec3(i + 1, j, 0), vec3(i + 1, j + 1, 0), vec3(i, j + 1, 0));
            }
        }
        const struct {
            const char* name;
            std::shared_ptr<const Shape> shape;
            float size;
        } shapes[] = {{"small triangles: ", randomSoup(3000, 1, 1, 0.08f).shape(), 1},
                      {"big triangles that cut each other: ", randomSoup(300, 2, 1, 1).shape(), 2},
                      {"a ball: ", ball(1, 24).shape(), 1},
                      {"every triangle twice: ", twice.shape(), 1},
                      {"a flat grid: ", grid.shape(), 20},
                      {"tiny: ", ball(1e-3f, 24).shape(), 1e-3f}};
        for (const auto& s : shapes) compareRays(engine, alone(s.shape), tricky(*s.shape, 60000, 41), s.size, s.name);
        for (const char* name : {"upper_arm_so101_v1", "sts3215_03a_v1", "moving_jaw_so101_v1"}) {
            if (meshes.empty()) break;
            Mesh mesh;
            std::string error;
            CHECK_MSG(loadStl(meshes + "/" + name + ".stl", mesh, error), error);
            const auto shape = std::make_shared<Shape>(shapeLike(mesh));
            const float size = brightest(simd::max(abs(shape->box().low), abs(shape->box().high)));
            compareRays(engine, alone(shape), tricky(*shape, 10000, 42), size, std::string(name) + ": ");
        }
    });
    test(who + "rays find the right thing among many, turned and moved", [&] {
        World world;
        const int round = world.add(ball(0.2f, 6).shape()), soup = world.add(randomSoup(60, 8, 0.2f, 0.16f).shape());
        IndependentDice dice(9);
        for (int i = 0; i < 80; ++i) {
            const Mat4 where =
                translation({dice.between(-1, 1), dice.between(-1, 1), dice.between(-1, 1)}) *
                rotationAboutAxis({dice.next() - 0.5, dice.next() - 0.5, dice.next() + 0.1}, dice.next() * kTwoPi);
            world.place(i % 2 ? round : soup, where, kGreyPlastic);
        }
        world.finish();
        std::vector<Ray> rays;
        for (int i = 0; i < 40000; ++i) {
            const float3 alongAxis = i % 2 ? vec3(0, 0, -1) : vec3(1, 0, 0);
            rays.push_back({dice.inBox(1.2f), i % 3 ? dice.direction() : alongAxis});
        }
        compareRays(engine, world, rays, 1, "");
    });
    test(who + "no ray gets out of a closed ball", [&] {
        const auto shape = ball(1, 40).shape();
        const World world = alone(shape);
        IndependentDice dice(700);
        std::vector<Ray> rays;
        for (int i = 0; i < 1000000; ++i) {
            const float3 from = dice.inBox(0.5f);
            const size_t t = 3 * static_cast<size_t>(dice.next() * shape->triangleCount());
            const float3 a = shape->corners()[shape->indices()[t]].position;
            const float3 b = shape->corners()[shape->indices()[t + 1]].position;
            float3 to = a;
            if (i % 4 == 1) to = (a + b) * 0.5f;
            if (i % 4 == 2) to = a + (b - a) * static_cast<float>(dice.next());
            if (i % 4 == 3) to = from + dice.direction();
            rays.push_back({from, simd::normalize(to - from)});
        }
        int escaped = 0, atEdges = 0;
        const std::vector<World::Hit> hits = engine.nearest(world, rays);
        for (size_t i = 0; i < hits.size(); ++i) {
            if (hits[i].thing >= 0) continue;
            if (i % 4 == 1 || i % 4 == 2) {
                ++atEdges;
            } else {
                ++escaped;
            }
        }
        CHECK_MSG(hits.size() == rays.size() && escaped == 0, number(escaped) + " of 500000 rays got out");
        CHECK_MSG(atEdges <= (engine.noRaySlipsThroughEdges ? 0 : 5000),
                  number(atEdges) + " of 500000 rays aimed at edges got out");
    });
}

struct MeasuredLight {
    double mean, error, worst;
};

Pictures picturesOfSeveralSeeds(const Candidate& engine, const std::shared_ptr<const World>& world, const View& view,
                                int samples, int mostBounces, uint32_t firstSeed = 1) {
    Pictures pictures;
    for (int k = 0; k < kSeeds; ++k) {
        Settings settings = fewThreads();
        settings.samplesPerPixel = std::max(samples / kSeeds, 1);
        settings.mostBounces = mostBounces;
        settings.seed = firstSeed + k;
        pictures.push_back(engine.unfilteredPicture(world, view, settings));
    }
    return pictures;
}

MeasuredLight measureLight(const Pictures& pictures, double wanted, int colour = 1) {
    const size_t pixels = pictures[0].light.size();
    double sum = 0, variance = 0, worst = 0;
    std::vector<double> means(pixels), spreads(pixels);
    for (size_t i = 0; i < pixels; ++i) {
        Tally one;
        for (const Picture& picture : pictures) one.add(picture.light[i][colour]);
        means[i] = one.mean();
        spreads[i] = one.standardError() * one.standardError();
        sum += means[i];
        variance += spreads[i];
    }
    for (size_t i = 0; i < pixels; ++i) {
        const double noise = std::sqrt(std::max(spreads[i], variance / pixels));
        worst = std::max(worst, std::fabs(means[i] - wanted) - 6 * noise);
    }
    return {sum / pixels, std::sqrt(variance) / pixels, worst};
}

void checkMeanLight(const Candidate& engine, const World& world, const View& view, int samples, int mostBounces,
                    double wanted, double within, double worst, const std::string& where) {
    const MeasuredLight got = measureLight(
        picturesOfSeveralSeeds(engine, std::make_shared<World>(world), view, samples, mostBounces), wanted);
    CHECK_MSG(got.error * 3 <= within,
              where + "not enough samples: standard error " + number(got.error) + " for a tolerance of " +
              number(within));
    CHECK_MSG(std::fabs(got.mean - wanted) <= within + kAllowedStandardErrors * got.error,
              where + "got " + number(got.mean) + " +- " + number(got.error) + ", wanted " + number(wanted) +
                  " within " + number(within));
    if (worst > 0) CHECK_MSG(got.worst < worst, where + "one pixel is off by " + number(got.worst));
}

void testKnownLight(const Candidate& engine) {
    const std::string who = engine.name + ": ";
    const double floorBrdf = 0.5 / 3.14159265;
    test(who + "white things disappear in an even room", [&] {
        const struct {
            const char* name;
            float rough;
            int metal;
        } looks[] = {{"plastic 0.5", 0.5f, 0},
                     {"plastic 0.1", 0.1f, 0},
                     {"metal 0.1", 0.1f, 1},
                     {"metal 0.42", 0.42f, 1},
                     {"metal 1", 1, 1}};
        for (const auto& look : looks) {
            World world;
            lightRoomEvenly(world, 1);
            world.place(world.add(ball(1, 60, 0, true).shape()), Mat4(),
                        {vec3(1), vec3(0), look.rough, static_cast<float>(look.metal), kPlain});
            world.finish();
            checkMeanLight(engine, world, viewOf({0, -6, 0}, {0, 0, 0}, 0.36, 40, 40), 400, 24, 1, 0.006, 0.05,
                           std::string(look.name) + ": ");
        }
        World hollow;
        lightRoomEvenly(hollow, 1);
        hollow.place(hollow.add(ball(1, 60, 0.1, true, true).shape()), Mat4(), {vec3(1), vec3(0), 0.5f, 0, kPlain});
        hollow.finish();
        const View inside = viewOf({0, 0, 0}, {0.3, 1, -0.4}, 1.2, 24, 24);
        const MeasuredLight usual = measureLight(
            picturesOfSeveralSeeds(reference(), std::make_shared<World>(hollow), inside, 2000, 24, 900), 1);
        checkMeanLight(engine, hollow, inside, 1600, 24, usual.mean, 0.006, 0, "from inside a hollow ball: ");
    });
    test(who + "a softbox on a matte floor, and its shadow", [&] {
        auto floor = [&](Vec3 radiance) {
            World world;
            addPaperFloor(world, 0.5f);
            addSoftbox(world, makeSoftbox({0, 0, 1}, {0.5, 0, 0}, {0, 0.3, 0}, radiance, 0, 0.3));
            return world;
        };
        const std::pair<Vec3, double> open[] = {{{0, 0, 0}, 0.4911567},
                                                {{0.8, 0.2, 0}, 0.2282874},
                                                {{4, 0, 0}, 0.0021653}};
        for (const auto& [at, light] : open) {
            World world = floor({1, 1, 1});
            world.finish();
            const View view = viewOfPoint(at, at + Vec3{0.3, -0.2, 0.5});
            const std::string where = "open floor at " + number(at.x) + ": ";
            checkMeanLight(engine, world, view, 20000, 1, floorBrdf * light, 0.004 * floorBrdf * light, 0, where);
        }
        World bright = floor({1e4, 1e4, 1e4});
        bright.finish();
        const View closeUp = viewOf({0.3, -0.2, 0.5}, {0, 0, 0}, 0.0005, 16, 16);
        const double brightLight = 1e4 * floorBrdf * 0.4911567;
        checkMeanLight(engine, bright, closeUp, 4000, 1, brightLight, brightLight * 0.005, 0,
                       "ten thousand times as bright: ");
        const struct {
            float height;
            std::vector<std::pair<double, double>> lightAt;
        } sheets[] = {{0.4f,
                       {{-0.4, 0},
                        {-0.2, 0.0623402},
                        {-0.1, 0.1432000},
                        {0, 0.2455784},
                        {0.1, 0.3422521},
                        {0.2, 0.4063836},
                        {0.4, 0.4075065}}},
                      {0.95f, {{-1, 0.0392621}, {0, 0.2455783}, {1, 0.1290069}}}};
        for (const auto& [height, lightAt] : sheets) {
            World world = floor({1, 1, 1});
            TriangleSoup sheet;
            sheet.addQuad(vec3(-20, -20, height), vec3(0, -20, height), vec3(0, 20, height), vec3(-20, 20, height));
            world.place(world.add(sheet.shape()), Mat4(), kGreyPlastic);
            world.finish();
            for (const auto& [x, light] : lightAt) {
                const View view = viewOfPoint({x, 0, 0}, {x + 0.02, -0.1, 0.2});
                const std::string where = "sheet at " + number(height) + ", floor at " + number(x) + ": ";
                checkMeanLight(engine, world, view, 20000, 1, floorBrdf * light, 0.0003, 0, where);
            }
        }
    });
    test(who + "no light gets into a tiny closed ball", [&] {
        World world;
        addPaperFloor(world, 0.5f);
        addSoftbox(world, makeSoftbox({0, 0, 2}, {0.5, 0, 0}, {0, 0.3, 0}, {1, 1, 1}, 0, 0.3));
        world.place(world.add(ball(0.002f, 24, 0, false, true).shape()), translation({0, 0, 1}), kGreyPlastic);
        world.finish();
        Settings settings = fewThreads();
        settings.samplesPerPixel = 400;
        settings.mostBounces = 8;
        double most = 0;
        const View fromInside = viewOf({0, 0, 1}, {0.001, 0.0005, 0.9992}, 1.2, 32, 32);
        const Picture seen = engine.unfilteredPicture(std::make_shared<World>(world), fromInside, settings);
        for (const float3& light : seen.light) most = std::max<double>(most, light.y);
        CHECK_MSG(most == 0, "light inside: " + number(most));
    });
}

TriangleSoup turnedOnLathe(const std::vector<float2>& outlineBottomToTop, int around) {
    TriangleSoup soup;
    auto at = [&](float2 p, int j) {
        const double turn = kTwoPi * (j % around) / around;
        return vec3(static_cast<float>(p.x * std::cos(turn)), static_cast<float>(p.x * std::sin(turn)), p.y);
    };
    for (size_t i = 0; i + 1 < outlineBottomToTop.size(); ++i) {
        for (int j = 0; j < around; ++j) {
            const float3 a = at(outlineBottomToTop[i], j), b = at(outlineBottomToTop[i], j + 1);
            const float3 c = at(outlineBottomToTop[i + 1], j + 1), d = at(outlineBottomToTop[i + 1], j);
            if (outlineBottomToTop[i].x > 0) soup.addTriangle(a, b, d);
            if (outlineBottomToTop[i + 1].x > 0) soup.addTriangle(b, c, d);
        }
    }
    return soup;
}

const float kScatterDistanceMetres = 0.0005f;
const float3 kScatterAlbedoOfColours = vec3(1.0f, 0.99f, 0.9f);

Look plasticOf(float3 scatterAlbedo, int kind = kPlain) {
    Look look = {vec3(1), vec3(0, 0, 1), 0.5f, 0, kind};
    look.scatterDistanceMetres = kScatterDistanceMetres;
    look.scatterAlbedo = scatterAlbedo;
    return look;
}

const char* const kColourNames[] = {"all goes on", "99% goes on", "90% goes on"};
const double kEnergyTolerance = 0.006;

void checkShareThatComesOut(const Candidate& engine, const TriangleSoup& body, const View& view, int kind, int samples,
                            double straight, const double (&wanted)[3], const std::string& where) {
    const double kErrorOfStoppingAfterFourTurns = 0.045;
    Pictures taken[2];
    const auto shape = body.shape();
    CHECK_MSG(shape->closed(), where + "the body is not closed");
    for (int black = 0; black < 2; ++black) {
        auto world = std::make_shared<World>();
        lightRoomEvenly(*world, 1);
        world->place(world->add(shape), Mat4(), plasticOf(black ? vec3(0.0f) : kScatterAlbedoOfColours, kind));
        world->finish();
        taken[black] = picturesOfSeveralSeeds(engine, world, view, samples, 200, 1 + 100 * black);
    }
    const MeasuredLight none = measureLight(taken[1], 0);
    const double coat = (none.mean - straight) / (1 - straight);
    CHECK_MSG(coat > 0.02 && coat < 0.8, where + "the coat and the empty part come to " + number(coat));
    for (int c = 0; c < 3; ++c) {
        if (wanted[c] < 0) continue;
        const MeasuredLight got = measureLight(taken[0], 1, c);
        const double out = (got.mean - coat) / (1 - coat), error = std::hypot(got.error, none.error) / (1 - coat);
        const double within = c == 0 ? kEnergyTolerance : kErrorOfStoppingAfterFourTurns;
        CHECK_MSG(error * 3 <= within,
                  where + kColourNames[c] + ": not enough samples: standard error " + number(error));
        CHECK_MSG(std::fabs(out - wanted[c]) <= within + kAllowedStandardErrors * error,
                  where + kColourNames[c] + ": " + number(out) + " +- " + number(error) + " comes out again, not " +
                      number(wanted[c]));
        if (c == 0) CHECK_MSG(got.worst < 0.05, where + "one pixel is off by " + number(got.worst));
    }
}

double lightFromCoat(const Candidate& engine) {
    const auto world = std::make_shared<World>();
    lightRoomEvenly(*world, 1);
    world->place(world->add(ball(0.05f, 60, 0, true).shape()), translation({0, 0, -0.05}), plasticOf(vec3(0.0f)));
    world->finish();
    const View view = viewOfPoint({0, 0, 0}, {0.02, -0.03, 0.08});
    return measureLight(picturesOfSeveralSeeds(engine, world, view, 20000, 1), 0).mean;
}

void testPlastic(const Candidate& engine) {
    const std::string who = engine.name + ": light through plastic: ";
    test(who + "a body in an even room keeps what it absorbs and nothing else", [&] {
        const double independentBallOf2[] = {1, 0.9739, 0.7817}, independentBallOf10[] = {1, 0.8942, -1};
        const double chandrasekharThick[] = {1, 0.7946, 0.4780}, lossless[] = {1, -1, -1};
        auto flies = [](double radius) {
            return 2 / square(2 * radius) * (1 - std::exp(-2 * radius) * (1 + 2 * radius));
        };
        auto from = [&](double radius) { return viewOf(Vec3{0, -6, 1} * radius, {0, 0, 0}, 0.36, 32, 32); };
        checkShareThatComesOut(engine, ball(2 * kScatterDistanceMetres, 60, 0, true), from(2 * kScatterDistanceMetres),
                               kPlain, 800, flies(2), independentBallOf2, "a ball of 2 steps: ");
        checkShareThatComesOut(engine, ball(10 * kScatterDistanceMetres, 60, 0, true),
                               from(10 * kScatterDistanceMetres), kPlain, 800, flies(10), independentBallOf10,
                               "a ball of 10 steps: ");
        checkShareThatComesOut(engine, ball(400 * kScatterDistanceMetres, 60, 0, true),
                               from(400 * kScatterDistanceMetres), kPlain, 800, 0, chandrasekharThick,
                               "a ball of 400 steps: ");
        const float wall = 6 * kScatterDistanceMetres, r = 0.02f, h = 0.03f;
        const std::vector<float2> outline = {vec2(0, 0),        vec2(r, 0),           vec2(r, h),
                                             vec2(r - wall, h), vec2(r - wall, wall), vec2(0, wall)};
        const TriangleSoup cup = turnedOnLathe(outline, 96);
        const View fromAbove = viewOf({0.02, -0.1, 0.11}, {0, 0, 0.015}, 0.5, 32, 32);
        checkShareThatComesOut(engine, cup, fromAbove, kPlain, 1600, 0, lossless, "a cup: ");
        checkShareThatComesOut(engine, cup, fromAbove, kPrinted, 1600, 0, lossless, "a cup with print lines: ");
    });
    test(who + "as much goes through a plate as should", [&] {
        const double kBack = 0.03, kThrough = 0.02;
        const struct {
            float steps;
            double back[3], through[3];
        } independentPlates[] = {{1, {0.4462, 0.4356, 0.3524}, {0.5538, 0.5447, 0.4751}},
                                 {4, {0.7534, 0.7093, 0.4732}, {0.2466, 0.2172, 0.0909}},
                                 {10, {0.8829, 0.7850, 0.4777}, {0.1171, 0.0666, 0.0039}}};
        for (const auto& plate : independentPlates) {
            const float thick = plate.steps * kScatterDistanceMetres, half = 0.15f;
            TriangleSoup soup;
            const float3 low[4] = {vec3(-half, -half, -thick), vec3(half, -half, -thick), vec3(half, half, -thick),
                                   vec3(-half, half, -thick)};
            float3 high[4];
            for (int i = 0; i < 4; ++i) high[i] = low[i] + vec3(0, 0, thick);
            soup.addQuad(high[0], high[1], high[2], high[3]);
            soup.addQuad(low[3], low[2], low[1], low[0]);
            for (int i = 0; i < 4; ++i) soup.addQuad(low[i], low[(i + 1) % 4], high[(i + 1) % 4], high[i]);
            const auto shape = soup.shape();
            CHECK_MSG(shape->closed(), "the plate is not closed");
            double together = 0;
            for (bool below : {false, true}) {
                const Vec3 at = {0, 0, below ? -thick : 0.0};
                const Vec3 from = at + Vec3{0.02, -0.03, below ? -0.08 : 0.08};
                const double coat = lightFromCoat(engine);
                World world;
                lightRoomEvenly(world, 0);
                addSoftbox(world, makeSoftbox({0, 0, 0.2}, {40, 0, 0}, {0, 40, 0}, {1, 1, 1}, 0, 0.3));
                world.place(world.add(shape), Mat4(), plasticOf(kScatterAlbedoOfColours));
                world.finish();
                const Pictures taken =
                    picturesOfSeveralSeeds(engine, std::make_shared<World>(world), viewOfPoint(at, from), 20000, 8);
                for (int c = 0; c < 3; ++c) {
                    const MeasuredLight got = measureLight(taken, 0, c);
                    const double wanted = below ? (1 - coat) * plate.through[c] : coat + (1 - coat) * plate.back[c];
                    const double within = below ? kThrough : kBack;
                    if (c == 0) together += got.mean;
                    CHECK_MSG(got.error * 3 <= kEnergyTolerance,
                              "not enough samples: standard error " + number(got.error));
                    CHECK_MSG(std::fabs(got.mean - wanted) <= within + kAllowedStandardErrors * got.error,
                              number(plate.steps) + " steps thick, " + (below ? "through it, " : "from above, ") +
                                  kColourNames[c] + ": got " + number(got.mean) + " +- " + number(got.error) +
                                  ", wanted " + number(wanted));
                }
            }
            CHECK_MSG(
                std::fabs(together - 1) < kEnergyTolerance,
                number(plate.steps) + " steps thick: " + number(together) + " of the light comes back or goes through");
        }
    });
    test(who + "a thick piece is as bright as its colour says", [&] {
        const double kThickColourTolerance = 0.035;
        for (float colour : {0.8f, 0.5f, 0.2f}) {
            const TriangleSoup body = ball(400 * kScatterDistanceMetres, 60, 0, true);
            const View view = viewOf(Vec3{0, -6, 1} * (400 * kScatterDistanceMetres), {0, 0, 0}, 0.36, 32, 32);
            Pictures taken[2];
            for (int black = 0; black < 2; ++black) {
                auto world = std::make_shared<World>();
                lightRoomEvenly(*world, 1);
                Look look = plasticOf(black ? vec3(0.0f) : scatterAlbedoFor(vec3(colour)));
                look.color = vec3(colour);
                world->place(world->add(body.shape()), Mat4(), look);
                world->finish();
                taken[black] = picturesOfSeveralSeeds(engine, world, view, 800, 24, 1 + 100 * black);
            }
            const MeasuredLight got = measureLight(taken[0], 1), none = measureLight(taken[1], 0);
            const double out = (got.mean - none.mean) / (1 - none.mean);
            CHECK_MSG(std::fabs(out - colour) <= kThickColourTolerance + kAllowedStandardErrors * got.error,
                      "a colour of " + number(colour) + " comes out as " + number(out));
        }
    });
}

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
                off += one.mean() - two.mean();
                spread += square(one.standardError()) + square(two.standardError());
                bright += two.mean();
            }
            const double z = off / std::sqrt(std::max(spread, 1e-30));
            if (std::fabs(off) > 0.01 * bright + kAllowedStandardErrors * std::sqrt(spread)) {
                ++far;
                if (which.empty()) {
                    which = " (first at " + number(x) + ", " + number(y) + ": " + number(100 * off / bright) + "%)";
                }
            }
            squares += z * z;
            ++tiles;
            difference += off;
            variance += spread;
            light += bright;
        }
    }
    const double off = difference / light, error = std::sqrt(variance) / light;
    CHECK_MSG(error < 0.001,
              where + "not enough samples: the whole picture is only known to " + number(100 * error) + "%");
    CHECK_MSG(std::fabs(off) < 0.002 + kAllowedStandardErrors * error,
              where + "the picture is " + number(100 * off) + " +- " + number(100 * error) + "% brighter");
    CHECK_MSG(far == 0,
              where + number(far) + " of " + number(tiles) + " tiles differ by more than their noise" + which);
    CHECK_MSG(squares / tiles < 1.5 && squares / tiles > 0.6,
              where + "the differences are " + number(std::sqrt(squares / tiles)) + " times what the noise explains");
}

void compareEngines(const Candidate& engine, const Candidate& other, const std::shared_ptr<const World>& world,
                    const View& view, int samples, const std::string& where) {
    const Pictures one = picturesOfSeveralSeeds(engine, world, view, samples, 24, 1);
    const Pictures two = picturesOfSeveralSeeds(other, world, view, samples, 24, 1001);
    comparePictures(one, two, view, where);
}

void testAgainstReference(const Candidate& engine) {
    const std::string who = engine.name + ": ";
    test(who + "another seed gives other noise", [&] {
        const auto world = smallStudio();
        Settings settings = fewThreads();
        settings.samplesPerPixel = 16;
        settings.seed = 1;
        const View view = viewOf({0.1, -0.9, 0.45}, {0, 0, 0.09}, 0.6, 96, 64);
        const Picture one = engine.unfilteredPicture(world, view, settings);
        const Picture again = engine.unfilteredPicture(world, view, settings);
        settings.seed = 2;
        const Picture other = engine.unfilteredPicture(world, view, settings);
        int same = 0, differ = 0;
        for (size_t i = 0; i < one.light.size(); ++i) {
            same += simd::all(one.light[i] == other.light[i]);
            differ += !simd::all(one.light[i] == again.light[i]);
        }
        CHECK_MSG(same < static_cast<int>(one.light.size()) / 50, number(same) + " pixels are the same");
        CHECK_MSG(differ == 0, number(differ) + " pixels differ between two runs with the same seed");
    });
    test(who + "the same picture as the reference, but for the noise", [&] {
        const View view = viewOf({0.1, -0.9, 0.45}, {0, 0, 0.09}, 0.6, 96, 64);
        compareEngines(engine, reference(), smallStudio(), view, 2048,
                       "balls of plastic and metal, a cup, a softbox: ");
    });
    test(who + "several lamps together give as much light as each of them alone", [&] {
        const Softbox lamps[] = {softboxAt({0.8, -0.3, 1.0}, 0.25, 0.2, {30, 30, 30}, 0.8, 0.2),
                                 softboxAt({-0.5, -0.6, 0.5}, 0.03, 0.03, {900, 800, 700}, 0, 0.3),
                                 softboxAt({0, -1.2, 0.3}, 0.3, 0.2, {1, 1, 2}, 0.35, 0.5),
                                 softboxAt({0.1, 0.7, 0.35}, 0.1, 0.05, {150, 100, 60}, 0, 0.3)};
        auto lit = [&](int which) {
            auto world = std::make_shared<World>(*smallStudio());
            world->room.softboxCount = 0;
            world->room.skyBrightnessAtHorizon = 0;
            for (int i = 0; i < 4; ++i) {
                if (which < 0 || which == i) addSoftbox(*world, lamps[i]);
            }
            Look white = plasticOf(vec3(0.99f), kPrinted);
            white.scatterDistanceMetres = 0.005f;
            world->place(world->add(ball(0.06f, 24).shape()), translation({0.05, -0.2, 0.06}), white);
            world->finish();
            return world;
        };
        const View view = viewOf({0.1, -0.9, 0.45}, {0, -0.05, 0.08}, 0.6, 96, 64);
        const Pictures together = picturesOfSeveralSeeds(engine, lit(-1), view, 3072, 24, 1);
        Pictures sum;
        for (int i = 0; i < 4; ++i) {
            const Pictures alone = picturesOfSeveralSeeds(engine, lit(i), view, 3072, 24, 2001 + 100 * i);
            if (i == 0) {
                sum = alone;
                continue;
            }
            for (size_t k = 0; k < sum.size(); ++k) {
                for (size_t p = 0; p < sum[k].light.size(); ++p) sum[k].light[p] += alone[k].light[p];
            }
        }
        comparePictures(together, sum, view, "four lamps: ");
    });
}

void testChip() {
    test("metal: the same picture every time, and light wherever the reference has it", [&] {
        const auto world = smallStudio();
        Settings settings = fewThreads();
        settings.samplesPerPixel = 8;
        settings.seed = 3;
        settings.skipsNoiseFilter = true;
        const View view = viewOf({0.1, -0.9, 0.45}, {0, 0, 0.09}, 0.6, 640, 400);
        auto take = [&] {
            MetalExposure exposure(world, view, settings);
            while (exposure.expose(1)) {}
            return exposure.picture();
        };
        const Picture first = take();
        int other = 0, dark = 0, worst = 0;
        const Picture usual = byReference(world, view, settings);
        for (size_t i = 0; i < first.light.size(); ++i) {
            dark += luminance(first.light[i]) <= 0 && luminance(usual.light[i]) > 0;
        }
        const int rounds = 60;
        for (int round = 0; round < rounds; ++round) {
            const Picture again = take();
            int differ = 0;
            for (size_t i = 0; i < first.light.size(); ++i) differ += !simd::all(first.light[i] == again.light[i]);
            other += differ > 0;
            worst = std::max(worst, differ);
        }
        CHECK_MSG(other == 0,
                  number(other) + " of " + number(rounds) + " pictures are not like the first, one of them in " +
                  number(worst) + " pixels");
        CHECK_MSG(dark == 0, number(dark) + " pixels have lost all their light");
    });
    test("metal: the filter hands out numbers, also for black things in bright light", [&] {
        auto world = std::make_shared<World>(*smallStudio());
        const Look blackPlastic = {vec3(0.017f), vec3(0), 0.54f, 0, kPlain};
        for (int i = 0; i < 3; ++i) {
            const Mat4 where = translation({-0.22 + 0.22 * i, -0.22, 0.1});
            world->place(world->add(ball(0.1f, 24).shape()), where, blackPlastic);
        }
        world->room.softboxes[0].radiance *= 1000.0f;
        world->finish();
        for (int samples : {1, 2, 4, 8, 16}) {
            long long wrong = 0, dark = 0;
            for (uint32_t seed = 1; seed <= 8; ++seed) {
                Settings settings;
                settings.samplesPerPixel = samples;
                settings.seed = seed;
                MetalExposure exposure(world, viewOf({0.1, -0.9, 0.45}, {0, -0.05, 0.09}, 0.6, 480, 320), settings);
                while (exposure.expose(16)) {}
                CHECK_MSG(exposure.failure().empty(), exposure.failure());
                for (const float3& light : exposure.picture().light) {
                    wrong += !(std::isfinite(light.x) && std::isfinite(light.y) && std::isfinite(light.z));
                    dark += simd::reduce_min(light) < 0;
                }
            }
            CHECK_MSG(wrong == 0,
                      number(samples) + " samples: " + number(wrong) + " pixels of 8 pictures are not numbers");
            CHECK_MSG(dark == 0,
                      number(samples) + " samples: " + number(dark) +
                      " pixels of 8 pictures have less light than none");
        }
    });
    test("metal: a stricter setting takes more samples, and the same seed the same picture", [&] {
        const auto world = smallStudio();
        const View view = viewOf({0.1, -0.5, 0.25}, {0, 0, 0.09}, 0.6, 320, 200);
        double before = 0;
        for (float noise : {2.0f, 1.0f, 0.5f, 0.35f}) {
            Settings settings;
            settings.seed = 3;
            settings.allowedNoiseOutOf255 = noise;
            std::vector<unsigned char> first;
            for (int round = 0; round < 3; ++round) {
                MetalExposure exposure(world, view, settings);
                while (exposure.expose(16)) {}
                const std::vector<unsigned char> print = exposure.developedRgb();
                if (round) {
                    int differ = 0;
                    for (size_t i = 0; i < print.size(); ++i) differ += print[i] != first[i];
                    CHECK_MSG(differ == 0,
                              "noise " + number(noise) + ": " + number(differ) + " of " + number(print.size()) +
                              " values are others the next time");
                    continue;
                }
                first = print;
                CHECK_MSG(exposure.samplesPerPixel() > 1.2 * before,
                          "noise " + number(noise) + " takes " + number(exposure.samplesPerPixel()) +
                          " samples, the setting before it " + number(before));
                before = exposure.samplesPerPixel();
            }
        }
    });
    test("metal: whether a ray hits anything, and what it hits, go together", [&] {
        const auto world = smallStudio();
        IndependentDice dice(31);
        std::vector<Ray> rays;
        for (int i = 0; i < 200000; ++i) rays.push_back({dice.inBox(0.5f), dice.direction()});
        int differ = 0, hit = 0;
        for (const MetalExposure::RayHit& answer : MetalExposure::intersect(*world, rays)) {
            differ += answer.isBlocked != (answer.hit.thing >= 0);
            hit += answer.isBlocked;
        }
        CHECK_MSG(differ == 0, number(differ) + " rays hit something and nothing");
        CHECK_MSG(hit > 1000 && hit < 199000, number(hit) + " rays hit anything");
    });
    test("metal: with the same random numbers almost the same picture as the reference", [&] {
        const auto world = smallStudio();
        Settings settings = fewThreads();
        settings.samplesPerPixel = 64;
        settings.seed = 5;
        const View view = viewOf({0.1, -0.9, 0.45}, {0, 0, 0.09}, 0.6, 192, 128);
        const Picture one = onTheChip().unfilteredPicture(world, view, settings);
        const Picture two = byReference(world, view, settings);
        int differ = 0;
        double difference = 0, light = 0;
        for (size_t i = 0; i < one.light.size(); ++i) {
            const double a = luminance(one.light[i]), b = luminance(two.light[i]);
            differ += std::fabs(a - b) > 0.001 * b + 1e-6;
            difference += a - b;
            light += b;
        }
        CHECK_MSG(differ < static_cast<int>(one.light.size()) / 10,
                  number(100.0 * differ / one.light.size()) + "% of the pixels differ by more than a thousandth");
        CHECK_MSG(std::fabs(difference / light) < 0.001,
                  "the picture is " + number(100 * difference / light) + "% brighter");
    });
    test("metal: patterns: wood grain and brushed metal are where the reference has them", [&] {
        const View view = viewOf({0.02, -0.16, 0.10}, {0, 0, 0.03}, 0.5, 192, 128);
        Settings settings = fewThreads();
        settings.samplesPerPixel = 64;
        settings.seed = 5;
        for (LookKind kind : {kWood, kBrushedMetal}) {
            const auto world = studioWithPattern(kind, translation({0, 0, 0.03}) * rotationFromRpy(0.3, -0.5, 0.8));
            const Picture one = onTheChip().unfilteredPicture(world, view, settings);
            const Picture two = byReference(world, view, settings);
            int differ = 0;
            for (size_t i = 0; i < one.light.size(); ++i) {
                differ += simd::length(one.light[i] - two.light[i]) > 0.01f * simd::length(two.light[i]) + 1e-6f;
            }
            CHECK_MSG(differ < static_cast<int>(one.light.size()) / 20,
                      (kind == kWood ? "wood: " : "metal: ") + number(100.0 * differ / one.light.size()) +
                      "% of the pixels differ by more than a hundredth");
        }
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
