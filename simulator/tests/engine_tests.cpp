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
    World::Hit onNamedThing;
    onNamedThing.distance = hit.distance + slack;
    ray.origin = transformPoint(placement.toLocal, ray.origin);
    ray.direction = transformDirection(placement.toLocal, ray.direction);
    return world.shapes()[world.shapeOf(hit.thing)]->nearestByBruteForce(ray, onNamedThing);
}

bool agreesWithBruteForce(const World& world, const World::Hit& hit, const Ray& ray, float directionLength,
                          float tolerance) {
    World::Hit truth;
    world.nearestByBruteForce(ray, truth);
    if (std::min(truth.distance, hit.distance) * directionLength < tolerance) return true;
    if (truth.thing < 0 || hit.thing < 0) return truth.thing < 0 && hit.thing < 0;
    const bool isAsFar = std::fabs(truth.distance - hit.distance) * directionLength < tolerance;
    return isAsFar && (truth.thing == hit.thing || hitsTheThingItNames(world, hit, ray, tolerance / directionLength));
}

const int kMostRaysBeside = 24;

Ray rayBeside(const Ray& ray, float sizeOfWorld, IndependentDice& dice) {
    const float directionLength = simd::length(ray.direction);
    Ray beside = ray;
    beside.origin += dice.direction() * sizeOfWorld * 3e-6f;
    beside.direction += dice.direction() * directionLength * 3e-6f;
    return beside;
}

struct ExpectedShadows {
    std::vector<char> hitsAnything, isTestable;
    std::vector<float> justBefore, justPast;

    explicit ExpectedShadows(size_t rays) : hitsAnything(rays), isTestable(rays), justBefore(rays), justPast(rays) {}

    void set(size_t ray, const World::Hit& truth, float distanceTolerance) {
        const float kFarBeyondEverything = 1e6f;
        const bool hits = truth.thing >= 0;
        const float room = std::max(distanceTolerance, 1e-4f * truth.distance);
        hitsAnything[ray] = hits;
        isTestable[ray] = !hits || truth.distance > 2 * room;
        justBefore[ray] = hits ? truth.distance - room : kFarBeyondEverything;
        justPast[ray] = hits ? truth.distance + room : kFarBeyondEverything;
    }
};

void compareShadowRays(const Candidate& engine, const World& world, const std::vector<Ray>& rays, float size,
                       const ExpectedShadows& expected, const std::string& where) {
    const std::vector<char> blockedBefore = engine.blocked(world, rays, expected.justBefore);
    const std::vector<char> blockedPast = engine.blocked(world, rays, expected.justPast);
    int differ = 0;
    for (size_t i = 0; i < rays.size(); ++i) {
        const bool isAsExpected = !blockedBefore[i] && (blockedPast[i] != 0) == (expected.hitsAnything[i] != 0);
        if (!expected.isTestable[i] || isAsExpected) continue;
        IndependentDice dice(i + 7);
        bool right = false;
        for (int k = 0; k < kMostRaysBeside && !right; ++k) {
            const Ray beside = rayBeside(rays[i], size, dice);
            right = world.blockedByBruteForce(beside, expected.justBefore[i]) == (blockedBefore[i] != 0) &&
                    world.blockedByBruteForce(beside, expected.justPast[i]) == (blockedPast[i] != 0);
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
    ExpectedShadows expectedShadows(rays.size());
    std::atomic<int> wrong{0}, found{0}, atEdges{0};
    std::string firstWrong;
    std::mutex mutex;
    const auto compareRay = [&](size_t i) {
        const float directionLength = simd::length(rays[i].direction), tolerance = 4e-5f * size;
        const World::Hit& hit = hits[i];
        World::Hit truth;
        world.nearestByBruteForce(rays[i], truth);
        found += truth.thing >= 0;
        bool right = agreesWithBruteForce(world, hit, rays[i], directionLength, tolerance);
        IndependentDice dice(i + 1);
        for (int k = 0; k < kMostRaysBeside && !right; ++k) {
            right = agreesWithBruteForce(world, hit, rayBeside(rays[i], size, dice), directionLength, tolerance);
            if (right) ++atEdges;
        }
        if (!right) {
            ++wrong;
            const std::lock_guard<std::mutex> lock(mutex);
            if (firstWrong.empty()) {
                firstWrong = "ray " + number(i) + " finds thing " + number(hit.thing) + " at " + number(hit.distance) +
                             ", there is " + number(truth.thing) + " at " + number(truth.distance);
            }
        }
        expectedShadows.set(i, truth, tolerance / directionLength);
    };
    const size_t kRaysPerPart = 256;
    inParallel(static_cast<int>(rays.size() / kRaysPerPart) + 1, kThreads, [&](int part) {
        const size_t end = std::min(rays.size(), (part + 1) * kRaysPerPart);
        for (size_t i = part * kRaysPerPart; i < end; ++i) compareRay(i);
    });
    const int mostWrong = engine.noRaySlipsThroughEdges ? 0 : static_cast<int>(rays.size() / 200);
    const int mostAtEdges = static_cast<int>(rays.size() / (engine.noRaySlipsThroughEdges ? 50 : 12)) + 1;
    CHECK_MSG(wrong <= mostWrong, where + number(wrong) + " of " + number(rays.size()) + " rays are wrong, " +
                                      number(atEdges) + " more are matters of rounding; " + firstWrong);
    CHECK_MSG(atEdges <= mostAtEdges, where + number(atEdges) + " rays right only for a ray beside them");
    CHECK_MSG(found > static_cast<int>(rays.size()) / 20, where + "only " + number(found) + " rays hit anything");
    if (engine.blocked) compareShadowRays(engine, world, rays, size, expectedShadows, where);
}

World worldOfOne(const std::shared_ptr<const Shape>& shape) {
    World world;
    world.place(world.add(shape), Mat4(), kGreyPlastic);
    world.finish();
    return world;
}

std::vector<Ray> trickyRays(const Shape& shape, int count, uint64_t seed) {
    IndependentDice dice(seed);
    std::vector<Ray> rays;
    for (int i = 0; i < count; ++i) {
        rays.push_back(trickyRay(shape, dice));
        rays.back().direction = simd::normalize(rays.back().direction);
    }
    return rays;
}

void testRaysAgainstBruteForce(const Candidate& engine, const std::string& meshes) {
    test(engine.name + ": rays find what asking every triangle finds", [&] {
        IndependentDice dice(5);
        const struct {
            const char* name;
            std::shared_ptr<const Shape> shape;
            float size;
        } shapes[] = {{"small triangles: ", randomSoup(3000, 1, 1, 0.08f).shape(), 1},
                      {"big triangles that cut each other: ", randomSoup(300, 2, 1, 1).shape(), 2},
                      {"a ball: ", ball(1, 24).shape(), 1},
                      {"every triangle twice: ", trianglesBackToBack(dice).shape(), 1},
                      {"a flat grid: ", flatGrid().shape(), 20},
                      {"tiny: ", ball(1e-3f, 24).shape(), 1e-3f}};
        for (const auto& [name, shape, size] : shapes) {
            compareRays(engine, worldOfOne(shape), trickyRays(*shape, 60000, 41), size, name);
        }
        for (const char* name : {"upper_arm_so101_v1", "sts3215_03a_v1", "moving_jaw_so101_v1"}) {
            if (meshes.empty()) break;
            Mesh mesh;
            std::string error;
            CHECK_MSG(loadStl(meshes + "/" + name + ".stl", mesh, error), error);
            const auto shape = std::make_shared<Shape>(shapeLike(mesh));
            const float size = brightest(simd::max(abs(shape->box().low), abs(shape->box().high)));
            compareRays(engine, worldOfOne(shape), trickyRays(*shape, 10000, 42), size, std::string(name) + ": ");
        }
    });
}

void testRaysAmongManyThings(const Candidate& engine) {
    test(engine.name + ": rays find the right thing among many, turned and moved", [&] {
        IndependentDice dice(9);
        const World world = worldInManyPlaces(dice);
        std::vector<Ray> rays;
        for (int i = 0; i < 40000; ++i) rays.push_back(rayAmongManyPlaces(i, dice));
        compareRays(engine, world, rays, 1, "");
    });
}

void testRaysInClosedBall(const Candidate& engine) {
    test(engine.name + ": no ray gets out of a closed ball", [&] {
        const auto shape = ball(1, 40).shape();
        const World world = worldOfOne(shape);
        IndependentDice dice(700);
        std::vector<Ray> rays;
        for (int i = 0; i < 1000000; ++i) rays.push_back(rayFromInsideUnitBall(*shape, aimOfRay(i), dice));
        int escaped = 0, atEdges = 0;
        const std::vector<World::Hit> hits = engine.nearest(world, rays);
        for (size_t i = 0; i < hits.size(); ++i) {
            if (hits[i].thing >= 0) continue;
            const AimFromInside aim = aimOfRay(i);
            const bool isAimedAtEdge = aim == AimFromInside::AtMiddleOfEdge || aim == AimFromInside::AtPlaceOnEdge;
            ++(isAimedAtEdge ? atEdges : escaped);
        }
        CHECK_MSG(hits.size() == rays.size() && escaped == 0, number(escaped) + " of 500000 rays got out");
        CHECK_MSG(atEdges <= (engine.noRaySlipsThroughEdges ? 0 : 5000),
                  number(atEdges) + " of 500000 rays aimed at edges got out");
    });
}

void testRays(const Candidate& engine, const std::string& meshes) {
    if (!engine.nearest) return;
    testRaysAgainstBruteForce(engine, meshes);
    testRaysAmongManyThings(engine);
    testRaysInClosedBall(engine);
}

struct MeasuredLight {
    double mean, standardError, worstPixelError;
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
    double sum = 0, variance = 0, worstPixelError = 0;
    std::vector<double> means(pixels), variances(pixels);
    for (size_t i = 0; i < pixels; ++i) {
        Tally pixel;
        for (const Picture& picture : pictures) pixel.add(picture.light[i][colour]);
        means[i] = pixel.mean();
        variances[i] = pixel.standardError() * pixel.standardError();
        sum += means[i];
        variance += variances[i];
    }
    for (size_t i = 0; i < pixels; ++i) {
        const double noise = std::sqrt(std::max(variances[i], variance / pixels));
        worstPixelError = std::max(worstPixelError, std::fabs(means[i] - wanted) - 6 * noise);
    }
    return {sum / pixels, std::sqrt(variance) / pixels, worstPixelError};
}

void checkMeanLight(const Candidate& engine, const World& world, const View& view, int samples, int mostBounces,
                    double wanted, double within, double mostPixelError, const std::string& where) {
    const MeasuredLight got = measureLight(
        picturesOfSeveralSeeds(engine, std::make_shared<World>(world), view, samples, mostBounces), wanted);
    CHECK_MSG(got.standardError * 3 <= within, where + "not enough samples: standard error " +
                                                   number(got.standardError) + " for a tolerance of " + number(within));
    CHECK_MSG(std::fabs(got.mean - wanted) <= within + kAllowedStandardErrors * got.standardError,
              where + "got " + number(got.mean) + " +- " + number(got.standardError) + ", wanted " + number(wanted) +
                  " within " + number(within));
    if (mostPixelError > 0)
        CHECK_MSG(got.worstPixelError < mostPixelError, where + "one pixel is off by " + number(got.worstPixelError));
}

void testWhiteThingsInEvenRoom(const Candidate& engine) {
    test(engine.name + ": white things disappear in an even room", [&] {
        const struct {
            const char* name;
            float roughness, metallic;
        } looks[] = {{"plastic 0.5", 0.5f, 0},
                     {"plastic 0.1", 0.1f, 0},
                     {"metal 0.1", 0.1f, 1},
                     {"metal 0.42", 0.42f, 1},
                     {"metal 1", 1, 1}};
        for (const auto& [name, roughness, metallic] : looks) {
            World world;
            lightRoomEvenly(world, 1);
            world.place(world.add(ball(1, 60, 0, Normals::Flat).shape()), Mat4(),
                        {vec3(1), vec3(0), roughness, metallic, kPlain});
            world.finish();
            checkMeanLight(engine, world, viewOf({0, -6, 0}, {0, 0, 0}, 0.36, 40, 40), 400, 24, 1, 0.006, 0.05,
                           std::string(name) + ": ");
        }
        const World hollow = whiteHollowBallInEvenRoom();
        const View inside = viewFromMiddleOfBall(24);
        const MeasuredLight byReferenceEngine = measureLight(
            picturesOfSeveralSeeds(reference(), std::make_shared<World>(hollow), inside, 2000, 24, 900), 1);
        checkMeanLight(engine, hollow, inside, 1600, 24, byReferenceEngine.mean, 0.006, 0,
                       "from inside a hollow ball: ");
    });
}

void testSoftboxAndShadow(const Candidate& engine) {
    test(engine.name + ": a softbox on a matte floor, and its shadow", [&] {
        const std::pair<Vec3, double> openPlaces[] = {
            {{0, 0, 0}, kPolygonLightUnderSoftbox}, {{0.8, 0.2, 0}, 0.2282874}, {{4, 0, 0}, 0.0021653}};
        for (const auto& [at, lambertPolygonLight] : openPlaces) {
            World world = floorUnderSoftbox(1);
            world.finish();
            const View view = viewOfPoint(at, at + Vec3{0.3, -0.2, 0.5});
            const double wanted = kFloorBrdf * lambertPolygonLight;
            checkMeanLight(engine, world, view, 20000, 1, wanted, 0.004 * kFloorBrdf * lambertPolygonLight, 0,
                           "open floor at " + number(at.x) + ": ");
        }
        const double kBrightRadiance = 1e4;
        World bright = floorUnderSoftbox(1, kBrightRadiance);
        bright.finish();
        const View closeUp = viewOf({0.3, -0.2, 0.5}, {0, 0, 0}, 0.0005, 16, 16);
        const double brightLight = kBrightRadiance * kFloorBrdf * kPolygonLightUnderSoftbox;
        checkMeanLight(engine, bright, closeUp, 4000, 1, brightLight, brightLight * 0.005, 0,
                       "ten thousand times as bright: ");
        const struct {
            float heightMetres;
            std::vector<std::pair<double, double>> lambertPolygonLightAtX;
        } sheets[] = {{0.4f,
                       {{-0.4, 0},
                        {-0.2, 0.0623402},
                        {-0.1, 0.1432000},
                        {0, 0.2455784},
                        {0.1, 0.3422521},
                        {0.2, 0.4063836},
                        {0.4, 0.4075065}}},
                      {0.95f, {{-1, 0.0392621}, {0, 0.2455783}, {1, 0.1290069}}}};
        for (const auto& [heightMetres, lambertPolygonLightAtX] : sheets) {
            World world = floorUnderSoftbox(1);
            coverLeftHalfOfFloor(world, heightMetres);
            world.finish();
            for (const auto& [x, lambertPolygonLight] : lambertPolygonLightAtX) {
                const View view = viewOfPoint({x, 0, 0}, {x + 0.02, -0.1, 0.2});
                checkMeanLight(engine, world, view, 20000, 1, kFloorBrdf * lambertPolygonLight, 0.0003, 0,
                               "sheet at " + number(heightMetres) + ", floor at " + number(x) + ": ");
            }
        }
    });
}

void testTinyClosedBall(const Candidate& engine) {
    test(engine.name + ": no light gets into a tiny closed ball", [&] {
        Settings settings = fewThreads();
        settings.samplesPerPixel = 400;
        settings.mostBounces = 8;
        const Picture seen = engine.unfilteredPicture(std::make_shared<World>(tinyClosedBallUnderSoftbox()),
                                                      viewFromMiddleOfTinyBall(32), settings);
        double most = 0;
        for (const float3& light : seen.light) most = std::max<double>(most, light.y);
        CHECK_MSG(most == 0, "light inside: " + number(most));
    });
}

void testRoundLamp(const Candidate& engine) {
    test(engine.name + ": a round lamp gives as much light as a square one of the same power, none of it from corners",
         [&] {
             const double kFarAwayMetres = 5;
             const auto lightFarBelow = [&](bool isRound) {
                 World world = floorUnderLampOfPowerFour(kFarAwayMetres, isRound);
                 world.finish();
                 return measureLight(picturesOfSeveralSeeds(engine, std::make_shared<World>(world),
                                                            viewOfPoint({0, 0, 0}, {0.3, -0.2, 0.5}), 20000, 1),
                                     0)
                     .mean;
             };
             const double round = lightFarBelow(true), square = lightFarBelow(false);
             CHECK_MSG(std::fabs(round / square - 1) < 0.01,
                       "far below, a round lamp gives " + number(round / square) + " of the square one's light");
             World lampOverMirror;
             TriangleSoup mirror;
             mirror.addQuad(vec3(-3, -3, 0), vec3(3, -3, 0), vec3(3, 3, 0), vec3(-3, 3, 0));
             lampOverMirror.place(lampOverMirror.add(mirror.shape()), Mat4(), {vec3(1), vec3(0), 0, 1, kPlain});
             addSoftbox(lampOverMirror, makeSoftbox({0, 0, 1}, {kRoundLampRadius, 0, 0}, {0, kRoundLampRadius, 0},
                                                    {4, 4, 4}, 0, 0.3, true));
             lampOverMirror.finish();
             const double kDiscRadiance = 4 * 4 / (kTwoPi / 2);
             const auto shareOfDiscSeenInMirror = [&](double x, double y) {
                 return measureLight(picturesOfSeveralSeeds(engine, std::make_shared<World>(lampOverMirror),
                                                            viewOfPoint({x, y - 0.6, 0}, {x, y - 1.2, 1}), 2000, 2),
                                     0)
                            .mean / kDiscRadiance;
             };
             for (const double side : {-1.0, 1.0}) {
                 const double onDisc = shareOfDiscSeenInMirror(0.25 * side, 0.25);
                 const double inCorner = shareOfDiscSeenInMirror(0.45 * side, 0.45);
                 CHECK_MSG(onDisc > 0.95 && onDisc < 1.05, "in a mirror, the disc shines " + number(onDisc) + " of its light");
                 CHECK_MSG(inCorner < 0.05, "in a mirror, a corner beside the disc shines " + number(inCorner));
             }
             for (const double sheetHeight : {0.0, 0.4}) {
                 World world = floorUnderLampOfPowerFour(1, true);
                 if (sheetHeight > 0) coverLeftHalfOfFloor(world, static_cast<float>(sheetHeight));
                 world.finish();
                 for (const double x : {-0.28, -0.2, 0.0, 0.2, 0.28}) {
                     const double wanted = kFloorBrdf * lambertDiscLight(x, 1, sheetHeight);
                     checkMeanLight(engine, world, viewOfPoint({x, 0, 0}, {x + 0.02, -0.1, 0.2}), 20000, 1, wanted,
                                    0.004, 0, "sheet at " + number(sheetHeight) + ", floor at " + number(x) + ": ");
                 }
             }
         });
}

void testKnownLight(const Candidate& engine) {
    testWhiteThingsInEvenRoom(engine);
    testSoftboxAndShadow(engine);
    testRoundLamp(engine);
    testTinyClosedBall(engine);
}

TriangleSoup turnedOnLathe(const std::vector<float2>& outlineBottomToTop, int columns) {
    TriangleSoup soup;
    const auto turned = [&](float2 radiusAndHeight, int column) {
        const double turn = kTwoPi * (column % columns) / columns, radius = radiusAndHeight.x;
        return vec3(static_cast<float>(radius * std::cos(turn)), static_cast<float>(radius * std::sin(turn)),
                    radiusAndHeight.y);
    };
    for (size_t i = 0; i + 1 < outlineBottomToTop.size(); ++i) {
        const float2 lower = outlineBottomToTop[i], upper = outlineBottomToTop[i + 1];
        for (int column = 0; column < columns; ++column) {
            const float3 a = turned(lower, column), b = turned(lower, column + 1);
            const float3 c = turned(upper, column + 1), d = turned(upper, column);
            if (lower.x > 0) soup.addTriangle(a, b, d);
            if (upper.x > 0) soup.addTriangle(b, c, d);
        }
    }
    return soup;
}

const float kScatterDistanceMetres = 0.0005f;
const float3 kScatterAlbedoOfColours = vec3(1.0f, 0.99f, 0.9f);

Look plasticOf(float3 scatterAlbedo, int kind = kPlain) {
    const float3 kAcrossPrintedLayers = vec3(0, 0, 1);
    Look look = {vec3(1), kAcrossPrintedLayers, 0.5f, 0, kind};
    look.scatterDistanceMetres = kScatterDistanceMetres;
    look.scatterAlbedo = scatterAlbedo;
    return look;
}

const char* const kColourNames[] = {"all goes on", "99% goes on", "90% goes on"};
const double kUnknownShare = -1;
const double kEnergyTolerance = 0.006;

void checkShareThatComesOut(const Candidate& engine, const TriangleSoup& body, const View& view, int kind, int samples,
                            double unscatteredShare, const double (&wantedShares)[3], const std::string& where) {
    const double kErrorOfStoppingAfterFourTurns = 0.045;
    const auto shape = body.shape();
    CHECK_MSG(shape->closed(), where + "the body is not closed");
    const auto picturesWithAlbedo = [&](float3 scatterAlbedo, uint32_t firstSeed) {
        auto world = std::make_shared<World>();
        lightRoomEvenly(*world, 1);
        world->place(world->add(shape), Mat4(), plasticOf(scatterAlbedo, kind));
        world->finish();
        return picturesOfSeveralSeeds(engine, world, view, samples, 200, firstSeed);
    };
    const Pictures scattering = picturesWithAlbedo(kScatterAlbedoOfColours, 1);
    const Pictures black = picturesWithAlbedo(vec3(0.0f), 101);
    const MeasuredLight fromBlack = measureLight(black, 0);
    const double coat = (fromBlack.mean - unscatteredShare) / (1 - unscatteredShare);
    CHECK_MSG(coat > 0.02 && coat < 0.8, where + "the coat and the empty part come to " + number(coat));
    for (int c = 0; c < 3; ++c) {
        if (wantedShares[c] == kUnknownShare) continue;
        const MeasuredLight got = measureLight(scattering, 1, c);
        const double share = (got.mean - coat) / (1 - coat);
        const double error = std::hypot(got.standardError, fromBlack.standardError) / (1 - coat);
        const bool isLossless = c == 0;
        const double within = isLossless ? kEnergyTolerance : kErrorOfStoppingAfterFourTurns;
        CHECK_MSG(error * 3 <= within,
                  where + kColourNames[c] + ": not enough samples: standard error " + number(error));
        CHECK_MSG(std::fabs(share - wantedShares[c]) <= within + kAllowedStandardErrors * error,
                  where + kColourNames[c] + ": " + number(share) + " +- " + number(error) + " comes out again, not " +
                      number(wantedShares[c]));
        if (isLossless) {
            CHECK_MSG(got.worstPixelError < 0.05, where + "one pixel is off by " + number(got.worstPixelError));
        }
    }
}

double lightFromCoat(const Candidate& engine) {
    const auto world = std::make_shared<World>();
    lightRoomEvenly(*world, 1);
    world->place(world->add(ball(0.05f, 60, 0, Normals::Flat).shape()), translation({0, 0, -0.05}),
                 plasticOf(vec3(0.0f)));
    world->finish();
    const View view = viewOfPoint({0, 0, 0}, {0.02, -0.03, 0.08});
    return measureLight(picturesOfSeveralSeeds(engine, world, view, 20000, 1), 0).mean;
}

const int kThickRadiusInSteps = 400;

TriangleSoup ballOfSteps(int radiusInSteps) {
    return ball(radiusInSteps * kScatterDistanceMetres, 60, 0, Normals::Flat);
}

View viewOfBallOfSteps(int radiusInSteps) {
    const double radius = radiusInSteps * kScatterDistanceMetres;
    return viewOf(Vec3{0, -6, 1} * radius, {0, 0, 0}, 0.36, 32, 32);
}

double shareThatFliesThroughBall(double radiusInSteps) {
    const double diameter = 2 * radiusInSteps;
    return 2 / square(diameter) * (1 - std::exp(-diameter) * (1 + diameter));
}

void testBodyInEvenRoom(const Candidate& engine) {
    test(engine.name + ": light through plastic: a body in an even room keeps what it absorbs and nothing else", [&] {
        const double independentBallOf2[] = {1, 0.9739, 0.7817}, independentBallOf10[] = {1, 0.8942, kUnknownShare};
        const double chandrasekharThick[] = {1, 0.7946, 0.4780}, lossless[] = {1, kUnknownShare, kUnknownShare};
        const auto checkBall = [&](int radiusInSteps, double unscatteredShare, const double (&wantedShares)[3]) {
            checkShareThatComesOut(engine, ballOfSteps(radiusInSteps), viewOfBallOfSteps(radiusInSteps), kPlain, 800,
                                   unscatteredShare, wantedShares, "a ball of " + number(radiusInSteps) + " steps: ");
        };
        checkBall(2, shareThatFliesThroughBall(2), independentBallOf2);
        checkBall(10, shareThatFliesThroughBall(10), independentBallOf10);
        checkBall(kThickRadiusInSteps, 0, chandrasekharThick);
        const float wall = 6 * kScatterDistanceMetres, radius = 0.02f, height = 0.03f;
        const std::vector<float2> outline = {
            vec2(0, 0),   vec2(radius, 0), vec2(radius, height), vec2(radius - wall, height), vec2(radius - wall, wall),
            vec2(0, wall)};
        const TriangleSoup cup = turnedOnLathe(outline, 96);
        const View fromAbove = viewOf({0.02, -0.1, 0.11}, {0, 0, 0.015}, 0.5, 32, 32);
        checkShareThatComesOut(engine, cup, fromAbove, kPlain, 1600, 0, lossless, "a cup: ");
        checkShareThatComesOut(engine, cup, fromAbove, kPrinted, 1600, 0, lossless, "a cup with print lines: ");
    });
}

struct Plate {
    float steps;
    double sharesBack[3], sharesThrough[3];
};

TriangleSoup slabBelowOrigin(float thickness) {
    const float half = 0.15f;
    const float3 low[4] = {vec3(-half, -half, -thickness), vec3(half, -half, -thickness), vec3(half, half, -thickness),
                           vec3(-half, half, -thickness)};
    float3 high[4];
    for (int i = 0; i < 4; ++i) high[i] = low[i] + vec3(0, 0, thickness);
    TriangleSoup soup;
    soup.addQuad(high[0], high[1], high[2], high[3]);
    soup.addQuad(low[3], low[2], low[1], low[0]);
    for (int i = 0; i < 4; ++i) soup.addQuad(low[i], low[(i + 1) % 4], high[(i + 1) % 4], high[i]);
    return soup;
}

double checkPlateAndMeasureLosslessLight(const Candidate& engine, const Plate& plate,
                                         const std::shared_ptr<const Shape>& shape, bool below) {
    const double kToleranceBack = 0.03, kToleranceThrough = 0.02;
    const float thickness = plate.steps * kScatterDistanceMetres;
    const Vec3 at = {0, 0, below ? -thickness : 0.0};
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
        const double wanted = below ? (1 - coat) * plate.sharesThrough[c] : coat + (1 - coat) * plate.sharesBack[c];
        const double within = below ? kToleranceThrough : kToleranceBack;
        CHECK_MSG(got.standardError * 3 <= kEnergyTolerance,
                  "not enough samples: standard error " + number(got.standardError));
        CHECK_MSG(std::fabs(got.mean - wanted) <= within + kAllowedStandardErrors * got.standardError,
                  number(plate.steps) + " steps thick, " + (below ? "through it, " : "from above, ") + kColourNames[c] +
                      ": got " + number(got.mean) + " +- " + number(got.standardError) + ", wanted " + number(wanted));
    }
    return measureLight(taken, 0, 0).mean;
}

void testLightThroughPlates(const Candidate& engine) {
    test(engine.name + ": light through plastic: as much goes through a plate as should", [&] {
        const Plate independentPlates[] = {{1, {0.4462, 0.4356, 0.3524}, {0.5538, 0.5447, 0.4751}},
                                           {4, {0.7534, 0.7093, 0.4732}, {0.2466, 0.2172, 0.0909}},
                                           {10, {0.8829, 0.7850, 0.4777}, {0.1171, 0.0666, 0.0039}}};
        for (const Plate& plate : independentPlates) {
            const auto shape = slabBelowOrigin(plate.steps * kScatterDistanceMetres).shape();
            CHECK_MSG(shape->closed(), "the plate is not closed");
            const double back = checkPlateAndMeasureLosslessLight(engine, plate, shape, false);
            const double through = checkPlateAndMeasureLosslessLight(engine, plate, shape, true);
            CHECK_MSG(std::fabs(back + through - 1) < kEnergyTolerance, number(plate.steps) +
                                                                            " steps thick: " + number(back + through) +
                                                                            " of the light comes back or goes through");
        }
    });
}

Look lookOfPrintedPart(std::optional<Vec3> paint = std::nullopt) {
    MeshList meshes;
    DrawItem part;
    part.meshIndex = meshes.add(makeSlab({0.05, 0.05, 0.01, 0.005, 0.001}));
    part.role = Role::Printed;
    part.paint = paint;
    return StudioSet().arrange({part}, meshes, 0)->placement(0).look;
}

MeasuredLight greenLightOfWall(const Candidate& engine, const Look& look, double millimetres, bool below) {
    const float thickness = static_cast<float>(millimetres / 1000);
    const Vec3 at = {0, 0, below ? -thickness : 0.0};
    World world;
    lightRoomEvenly(world, 0);
    addSoftbox(world, makeSoftbox({0, 0, 0.2}, {40, 0, 0}, {0, 40, 0}, {1, 1, 1}, 0, 0.3));
    world.place(world.add(slabBelowOrigin(thickness).shape()), Mat4(), look);
    world.finish();
    const View view = viewOfPoint(at, at + Vec3{0.02, -0.03, below ? -0.08 : 0.08});
    return measureLight(picturesOfSeveralSeeds(engine, std::make_shared<World>(world), view, 40000, 8), 0);
}

void testPrintedWalls(const Candidate& engine) {
    test(engine.name + ": light through plastic: printed walls let through as much as published for PLA", [&] {
        const struct {
            double millimetres, leastThrough, mostThrough;
        } published[] = {{0.4, 0.54, 0.74}, {0.8, 0.36, 0.65}, {1.2, 0.24, 0.58}, {2, 0.12, 0.48}, {3, 0.05, 0.39}, {4, 0.02, 0.32}};
        for (const auto& [millimetres, least, most] : published) {
            const MeasuredLight through = greenLightOfWall(engine, lookOfPrintedPart(), millimetres, true);
            CHECK_MSG(through.mean > least && through.mean < most,
                      number(millimetres) + " mm: " + number(through.mean) + " +- " + number(through.standardError) +
                          " goes through, published are " + number(least) + " to " + number(most));
        }
    });
    test(engine.name + ": light through plastic: a printed wall painted black lets almost no light through", [&] {
        const MeasuredLight through = greenLightOfWall(engine, lookOfPrintedPart(Vec3{0.15, 0.15, 0.15}), 0.8, true);
        CHECK_MSG(through.mean < 0.01, number(through.mean) + " goes through");
    });
    test(engine.name + ": light through plastic: a printed wall of 6 mm is as bright as its colour says", [&] {
        const double kGreenOfTheArm = 0.788, kScreenToLinearExponent = 2.2, coat = lightFromCoat(engine);
        const auto checkPart = [&](std::optional<Vec3> paint, double wanted, double tolerance) {
            Look look = lookOfPrintedPart(paint);
            look.kind = kPlain;
            const MeasuredLight back = greenLightOfWall(engine, look, 6, false);
            const double share = (back.mean - coat) / (1 - coat), error = back.standardError / (1 - coat);
            CHECK_MSG(error < tolerance / 4 && std::fabs(share - wanted) < tolerance,
                      number(share) + " +- " + number(error) + " comes back of " + number(wanted));
        };
        checkPart(std::nullopt, kGreenOfTheArm, 0.01);
        for (const double green : {0.5, 0.73, 0.85}) {
            checkPart(Vec3{green, green, green}, std::pow(green, kScreenToLinearExponent), 0.03);
        }
    });
}

void testColourOfThickPieces(const Candidate& engine) {
    test(engine.name + ": light through plastic: a thick piece is as bright as its colour says", [&] {
        const double kThickColourTolerance = 0.035;
        for (float colour : {0.8f, 0.5f, 0.2f}) {
            const auto thickBall = ballOfSteps(kThickRadiusInSteps).shape();
            const auto picturesWithAlbedo = [&](float3 scatterAlbedo, uint32_t firstSeed) {
                auto world = std::make_shared<World>();
                lightRoomEvenly(*world, 1);
                Look look = plasticOf(scatterAlbedo);
                look.color = vec3(colour);
                world->place(world->add(thickBall), Mat4(), look);
                world->finish();
                return picturesOfSeveralSeeds(engine, world, viewOfBallOfSteps(kThickRadiusInSteps), 800, 24,
                                              firstSeed);
            };
            const Pictures scattering = picturesWithAlbedo(scatterAlbedoFor(vec3(colour)), 1);
            const Pictures black = picturesWithAlbedo(vec3(0.0f), 101);
            const MeasuredLight got = measureLight(scattering, 1), fromBlack = measureLight(black, 0);
            const double share = (got.mean - fromBlack.mean) / (1 - fromBlack.mean);
            CHECK_MSG(std::fabs(share - colour) <= kThickColourTolerance + kAllowedStandardErrors * got.standardError,
                      "a colour of " + number(colour) + " comes out as " + number(share));
        }
    });
}

void testPlastic(const Candidate& engine) {
    testBodyInEvenRoom(engine);
    testLightThroughPlates(engine);
    testPrintedWalls(engine);
    testColourOfThickPieces(engine);
}

const int kTilePixels = 8;

struct TileDifference {
    double difference = 0, variance = 0, light = 0;
};

TileDifference compareTile(const Pictures& a, const Pictures& b, int width, int left, int top) {
    TileDifference tile;
    for (int y = top; y < top + kTilePixels; ++y) {
        for (int x = left; x < left + kTilePixels; ++x) {
            const size_t pixel = static_cast<size_t>(y) * width + x;
            Tally one, two;
            for (const Picture& picture : a) one.add(luminance(picture.light[pixel]));
            for (const Picture& picture : b) two.add(luminance(picture.light[pixel]));
            tile.difference += one.mean() - two.mean();
            tile.variance += square(one.standardError()) + square(two.standardError());
            tile.light += two.mean();
        }
    }
    return tile;
}

void comparePictures(const Pictures& a, const Pictures& b, const View& view, const std::string& where) {
    TileDifference whole;
    double sumOfSquaredScores = 0;
    int tiles = 0, farOff = 0;
    std::string firstFarOff;
    for (int y = 0; y + kTilePixels <= view.height; y += kTilePixels) {
        for (int x = 0; x + kTilePixels <= view.width; x += kTilePixels) {
            const TileDifference tile = compareTile(a, b, view.width, x, y);
            const double standardScore = tile.difference / std::sqrt(std::max(tile.variance, 1e-30));
            const double mostDifference = 0.01 * tile.light + kAllowedStandardErrors * std::sqrt(tile.variance);
            if (std::fabs(tile.difference) > mostDifference) {
                ++farOff;
                if (firstFarOff.empty()) {
                    firstFarOff = " (first at " + number(x) + ", " + number(y) + ": " +
                                  number(100 * tile.difference / tile.light) + "%)";
                }
            }
            sumOfSquaredScores += standardScore * standardScore;
            ++tiles;
            whole.difference += tile.difference;
            whole.variance += tile.variance;
            whole.light += tile.light;
        }
    }
    const double off = whole.difference / whole.light, error = std::sqrt(whole.variance) / whole.light;
    CHECK_MSG(error < 0.001,
              where + "not enough samples: the whole picture is only known to " + number(100 * error) + "%");
    CHECK_MSG(std::fabs(off) < 0.002 + kAllowedStandardErrors * error,
              where + "the picture is " + number(100 * off) + " +- " + number(100 * error) + "% brighter");
    CHECK_MSG(farOff == 0,
              where + number(farOff) + " of " + number(tiles) + " tiles differ by more than their noise" + firstFarOff);
    const double meanSquaredScore = sumOfSquaredScores / tiles;
    CHECK_MSG(meanSquaredScore < 1.5 && meanSquaredScore > 0.6,
              where + "the differences are " + number(std::sqrt(meanSquaredScore)) + " times what the noise explains");
}

void compareEngines(const Candidate& engine, const Candidate& other, const std::shared_ptr<const World>& world,
                    const View& view, int samples, const std::string& where) {
    const Pictures one = picturesOfSeveralSeeds(engine, world, view, samples, 24, 1);
    const Pictures two = picturesOfSeveralSeeds(other, world, view, samples, 24, 1001);
    comparePictures(one, two, view, where);
}

void testOtherSeedOtherNoise(const Candidate& engine) {
    test(engine.name + ": another seed gives other noise", [&] {
        const auto world = smallStudio();
        Settings settings = fewThreads();
        settings.samplesPerPixel = 16;
        settings.seed = 1;
        const View view = viewOfSmallStudio(96, 64);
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
}

void testSamePictureAsReference(const Candidate& engine) {
    test(engine.name + ": the same picture as the reference, but for the noise", [&] {
        compareEngines(engine, reference(), smallStudio(), viewOfSmallStudio(96, 64), 2048,
                       "balls of plastic and metal, a cup, a softbox: ");
    });
}

void addLight(Pictures& sum, const Pictures& more) {
    for (size_t k = 0; k < sum.size(); ++k) {
        for (size_t pixel = 0; pixel < sum[k].light.size(); ++pixel) sum[k].light[pixel] += more[k].light[pixel];
    }
}

void testSumOfLamps(const Candidate& engine) {
    test(engine.name + ": several lamps together give as much light as each of them alone", [&] {
        const std::vector<Softbox> lamps = {studioSoftbox(),
                                            softboxAt({-0.5, -0.6, 0.5}, 0.03, 0.03, {900, 800, 700}, 0, 0.3),
                                            softboxAt({0, -1.2, 0.3}, 0.3, 0.2, {1, 1, 2}, 0.35, 0.5),
                                            softboxAt({0.1, 0.7, 0.35}, 0.1, 0.05, {150, 100, 60}, 0, 0.3)};
        const auto studioLitBy = [](const std::vector<Softbox>& softboxes) {
            auto world = std::make_shared<World>(*smallStudio());
            world->room.softboxCount = 0;
            world->room.skyBrightnessAtHorizon = 0;
            for (const Softbox& softbox : softboxes) addSoftbox(*world, softbox);
            Look white = plasticOf(vec3(0.99f), kPrinted);
            white.scatterDistanceMetres = 0.005f;
            world->place(world->add(ball(0.06f, 24).shape()), translation({0.05, -0.2, 0.06}), white);
            world->finish();
            return world;
        };
        const View view = viewOf({0.1, -0.9, 0.45}, {0, -0.05, 0.08}, 0.6, 96, 64);
        const Pictures together = picturesOfSeveralSeeds(engine, studioLitBy(lamps), view, 3072, 24, 1);
        Pictures sum = picturesOfSeveralSeeds(engine, studioLitBy({lamps[0]}), view, 3072, 24, 2001);
        for (int i = 1; i < 4; ++i) {
            addLight(sum, picturesOfSeveralSeeds(engine, studioLitBy({lamps[i]}), view, 3072, 24, 2001 + 100 * i));
        }
        comparePictures(together, sum, view, "four lamps: ");
    });
}

void testPhotoRoomLikeReference(const Candidate& engine) {
    test(engine.name + ": the room of the photo as the reference shows it, but for the noise", [&] {
        auto world = std::make_shared<World>(*photoRoom());
        world->place(world->add(ball(0.12f, 24).shape()), translation({0.1, 0, 0.12}), kLightPlastic);
        world->place(world->add(ball(0.10f, 24).shape()), translation({-0.2, 0.2, 0.1}),
                     {vec3(0.9f), vec3(0), 0.2f, 1, kPlain});
        world->finish();
        const View view = viewOf({0.9, -0.8, 0.5}, {0, 0, 0}, 1.0, 96, 64);
        compareEngines(engine, reference(), world, view, 2048, "two balls in the room: ");
    });
}

void testAgainstReference(const Candidate& engine) {
    testOtherSeedOtherNoise(engine);
    testSamePictureAsReference(engine);
    testSumOfLamps(engine);
}

void testChipRepeatsItsPicture() {
    test("metal: the same picture every time, and light wherever the reference has it", [] {
        const auto world = smallStudio();
        Settings settings = fewThreads();
        settings.samplesPerPixel = 8;
        settings.seed = 3;
        settings.skipsNoiseFilter = true;
        const View view = viewOfSmallStudio(640, 400);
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
}

void testFilterHandsOutNumbers() {
    test("metal: the filter hands out numbers, also for black things in bright light", [] {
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
}

void testStricterNoiseTakesMoreSamples() {
    test("metal: a stricter setting takes more samples, and the same seed the same picture", [] {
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
}

void testBlockedAndHitAgree() {
    test("metal: whether a ray hits anything, and what it hits, go together", [] {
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
}

void testSameRandomNumbers() {
    test("metal: with the same random numbers almost the same picture as the reference", [] {
        const auto world = smallStudio();
        Settings settings = fewThreads();
        settings.samplesPerPixel = 64;
        settings.seed = 5;
        const View view = viewOfSmallStudio(192, 128);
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
}

void testPatternsOnChip() {
    test("metal: patterns: wood grain and brushed metal are where the reference has them", [] {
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

void testChip() {
    testChipRepeatsItsPicture();
    testFilterHandsOutNumbers();
    testStricterNoiseTakesMoreSamples();
    testBlockedAndHitAgree();
    testSameRandomNumbers();
    testPatternsOnChip();
}
}

void testShadersCompile() {
    test("metal: the shaders compile", [] {
        std::string why;
        MetalExposure::available(&why);
        CHECK_MSG(why.find("do not compile") == std::string::npos, why);
    });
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
        if (engine.name != reference().name) testPhotoRoomLikeReference(engine);
    }
    if (chip && !broken) testChip();
}
