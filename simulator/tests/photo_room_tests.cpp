#include "photo_room_tests.h"

#include <filesystem>
#include <fstream>
#include <unistd.h>

#include "pathtracer/hdr_file.h"
#include "pathtracer_testing.h"

namespace {

const double kCameraAboveFloor = 1.557;
const double kWindowColumn = 1247;
const double kPictureOverPhoto = 1.9;
const float2 kWindowLowFromCamera = vec2(-0.50f, -1.32f), kWindowHighFromCamera = vec2(0.57f, 0.62f);
const float3 kCamera = vec3(0.09f, 0, static_cast<float>(kFloorOfPhotoRoom + kCameraAboveFloor));
const float kWindowWallX = kCamera.x + 1.245f * static_cast<float>(kCameraAboveFloor);
const Look kBlack{vec3(0), vec3(0), 1, 1, kPlain};
const Look kMirror{vec3(1), vec3(0), 0, 1, kPlain};

const HdrPicture& photo() {
    static const HdrPicture picture = readHdr(TEST_ROOM_PHOTO).value();
    return picture;
}

float3 photoAround(float3 direction, int reach) {
    const HdrPicture& picture = photo();
    const double column = kWindowColumn - std::atan2(direction.y, direction.x) / kTwoPi * picture.width;
    const double row = (0.5 - std::asin(direction.z) / (kTwoPi / 2)) * picture.height;
    float3 sum = vec3(0);
    for (int y = -reach; y <= reach; ++y) {
        for (int x = -reach; x <= reach; ++x) {
            const int atX = (static_cast<int>(std::floor(column)) + x + 2 * picture.width) % picture.width;
            sum += picture.at(atX, std::clamp(static_cast<int>(row) + y, 0, picture.height - 1));
        }
    }
    return sum / square(2 * reach + 1);
}

Tally lightFrom(const World& world, float3 eye, float3 toward, int paths) {
    const int kMostBounces = 8;
    Tally tally;
    for (int i = 0; i < paths; ++i) {
        const Ray ray{eye, simd::normalize(toward)};
        tally.add(luminance(tracePath(world, world.room, coatReflectanceTable().data(), ray, randomFor(i, 3, 1, 7),
                                      kMostBounces).light));
    }
    return tally;
}

float3 colorSeen(const World& world, float3 eye, float3 toward) {
    const Ray ray{eye, simd::normalize(toward)};
    return tracePath(world, world.room, coatReflectanceTable().data(), ray, randomFor(0, 3, 1, 7), 1).light;
}

void addQuad(World& world, float3 a, float3 b, float3 c, float3 d, const Look& look) {
    TriangleSoup quad;
    quad.addQuad(a, b, c, d);
    world.place(world.add(quad.shape()), Mat4(), look);
}

void addCardAtTableHeight(World& world, const Look& look) {
    addQuad(world, vec3(0.04f, -0.05f, 0), vec3(0.14f, -0.05f, 0), vec3(0.14f, 0.05f, 0), vec3(0.04f, 0.05f, 0), look);
}

const float3 kAboveCard = vec3(0.09f, 0, 0.2f);

void testReadsHdr() {
    test("room photo: a pixel of an .hdr file has the light that its four bytes stand for", [] {
        const std::vector<unsigned char> bytes = {2,       2, 0, 8, 128 + 8, 128, 4,       64,  64, 64, 64, 128 + 4, 0,
                                                  128 + 8, 32, 128 + 7, 129, 1,   131};
        const std::filesystem::path path =
            std::filesystem::temp_directory_path() / ("tiny-" + std::to_string(getpid()) + ".hdr");
        {
            std::ofstream file(path, std::ios::binary);
            file << "#?RADIANCE\nFORMAT=32-bit_rle_rgbe\n\n-Y 1 +X 8\n";
            file.write(reinterpret_cast<const char*>(bytes.data()), static_cast<std::streamsize>(bytes.size()));
        }
        const std::optional<HdrPicture> picture = readHdr(path);
        std::filesystem::remove(path);
        CHECK(picture && picture->width == 8 && picture->height == 1);
        if (!picture) return;
        const auto isNear = [](float3 color, float3 wanted) {
            return simd::all(simd::abs(color - wanted) <= 0.01f * wanted);
        };
        CHECK(isNear(picture->at(0, 0), vec3(1, 0.5f, 0.25f)));
        CHECK(isNear(picture->at(6, 0), vec3(1, 0, 0.25f)));
        CHECK(isNear(picture->at(7, 0), vec3(4, 0, 1)));
    });
}

void testBoardShadesFloor() {
    test("room photo: a board close above the floor takes most of the light below it, and little far away", [] {
        const float floor = static_cast<float>(kFloorOfPhotoRoom);
        const auto lightOnFloor = [&](bool hasBoard, float3 place) {
            World world = *photoRoom();
            if (hasBoard) {
                const float z = floor + 0.1f;
                addQuad(world, vec3(-0.3f, -0.3f, z), vec3(0.5f, -0.3f, z), vec3(0.5f, 0.3f, z), vec3(-0.3f, 0.3f, z),
                        kBlack);
            }
            world.finish();
            return lightFrom(world, place + vec3(0.05f, 0, 0.05f), vec3(-1, 0, -1), 20000).mean();
        };
        const auto shareLeft = [&](float3 place) { return lightOnFloor(true, place) / lightOnFloor(false, place); };
        const double below = shareLeft(vec3(0.1f, 0, floor)), farAway = shareLeft(vec3(-1.9f, -1.2f, floor));
        CHECK_MSG(below < 0.3, number(below) + " of the light is left below the board");
        CHECK_MSG(farAway > 0.95, number(farAway) + " of the light is left far away");
    });
}

void testKnownColors() {
    test("room photo: curtain, window, wall and ceiling have the colors that OpenCV reads from the photo", [] {
        struct Known {
            const char* what;
            int column, row;
            float3 color;
        };
        const Known kKnown[] = {{"curtain", 1060, 540, vec3(0.0297f, 0.0319f, 0.0352f)},
                                {"window", 1202, 472, vec3(41.6f, 50.7f, 59.7f)},
                                {"wall", 1500, 540, vec3(0.393f, 0.345f, 0.314f)},
                                {"ceiling", 500, 60, vec3(0.700f, 0.617f, 0.545f)}};
        const int kWidth = 2048, kHeight = 1024, kReach = 10;
        const auto world = photoRoom();
        for (const Known& known : kKnown) {
            float3 sum = vec3(0);
            for (int y = known.row - kReach; y <= known.row + kReach; ++y) {
                for (int x = known.column - kReach; x <= known.column + kReach; ++x) {
                    const double toLeft = (kWindowColumn - x - 0.5) / kWidth * kTwoPi;
                    const double up = (0.5 - (y + 0.5) / kHeight) * kTwoPi / 2;
                    sum += colorSeen(*world, kCamera,
                                     vec3(static_cast<float>(std::cos(up) * std::cos(toLeft)),
                                          static_cast<float>(std::cos(up) * std::sin(toLeft)),
                                          static_cast<float>(std::sin(up))));
                }
            }
            const float3 seen = sum / static_cast<float>(square(2 * kReach + 1) * kPictureOverPhoto);
            CHECK_MSG(simd::all(simd::abs(seen - known.color) < 0.08f * known.color),
                      std::string(known.what) + ": " + number(seen.x) + ", " + number(seen.y) + ", " + number(seen.z));
        }
    });
}

void testSeesPhoto() {
    test("room photo: from where it was taken it looks as it was, with its left on the left", [] {
        const auto world = photoRoom();
        IndependentDice dice(1);
        int compared = 0, alike = 0;
        while (compared < 2000) {
            const float3 direction = dice.direction();
            if (direction.z < -0.4f) continue;
            const float3 wanted = photoAround(direction, 1) * static_cast<float>(kPictureOverPhoto);
            ++compared;
            alike += simd::all(simd::abs(colorSeen(*world, kCamera, direction) - wanted) < 0.1f * wanted);
        }
        CHECK_MSG(alike > 0.93 * compared, number(alike) + " of " + number(compared) + " directions are alike");
    });
}

void testEmptyFloorLooksLikePhoto() {
    test("room photo: the light of the room makes the empty floor look as in the photo", [] {
        const auto world = photoRoom();
        IndependentDice dice(2);
        Tally seenOverWanted;
        for (int i = 0; i < 40; ++i) {
            const float3 place = kCamera + vec3(dice.inBox(1).x * 1.4f, dice.inBox(1).y * 1.2f,
                                                static_cast<float>(-kCameraAboveFloor));
            const float3 toward = simd::normalize(place - kCamera);
            const double wanted = luminance(photoAround(toward, 0)) * kPictureOverPhoto;
            seenOverWanted.add(lightFrom(*world, kCamera, toward, 4000).mean() / wanted);
        }
        CHECK_NEAR(seenOverWanted.mean(), 1.0, 0.03, "");
    });
}

void testBoardDarkensCard() {
    test("room photo: a board before the window takes the window's share of the light from a white card", [] {
        const double kShareOfWindow = 0.532;
        const auto lightOnCard = [](bool hasBoard) {
            World world = *photoRoom();
            addCardAtTableHeight(world, kPureWhitePlastic);
            const float x = kWindowWallX - 0.02f;
            if (hasBoard) {
                addQuad(world, vec3(x, -0.6f, -0.55f), vec3(x, 0.7f, -0.55f), vec3(x, 0.7f, 1.6f),
                        vec3(x, -0.6f, 1.6f), kBlack);
            }
            world.finish();
            return lightFrom(world, kAboveCard, vec3(0, 0, -1), 60000).mean();
        };
        CHECK_NEAR(lightOnCard(true) / lightOnCard(false), 1 - kShareOfWindow, 0.03, "");
    });
}

void testDarkWithoutLight() {
    test("room photo: with the lamp and the photo off, everything is black", [] {
        World world = *photoRoom();
        addCardAtTableHeight(world, kPureWhitePlastic);
        world.finish();
        world.room.softboxCount = 0;
        world.room.photoBrightness = 0;
        IndependentDice dice(3);
        double sum = 0;
        const float3 kOutside = vec3(4, -4, 2);
        for (int i = 0; i < 2000; ++i) sum += lightFrom(world, i % 2 ? kCamera : kOutside, dice.direction(), 1).mean();
        CHECK_MSG(sum == 0, number(sum));
    });
}

void testMirror() {
    test("room photo: a small mirror ball where the photo was taken shows what is there, the right way round", [] {
        const float kRadius = 0.01f;
        World world = *photoRoom();
        world.place(world.add(ball(kRadius, 200).shape()), translation({kCamera.x, kCamera.y, kCamera.z}), kMirror);
        world.finish();
        IndependentDice dice(4);
        int compared = 0, alike = 0;
        while (compared < 500) {
            const float3 outward = dice.direction(), toEye = simd::normalize(outward + 0.8f * dice.direction());
            const float3 mirrored = simd::reflect(-toEye, outward);
            if (dot(toEye, outward) < 0.3f || mirrored.z < -0.4f) continue;
            const double wanted = luminance(photoAround(mirrored, 2)) * kPictureOverPhoto;
            const float3 eye = kCamera + outward * kRadius + toEye * 0.3f;
            const double seen = lightFrom(world, eye, -toEye, 64).mean();
            ++compared;
            alike += std::fabs(seen - wanted) < 0.15 * wanted;
        }
        CHECK_MSG(alike > 0.85 * compared, number(alike) + " of " + number(compared) + " directions are alike");
    });
}

void testMirrorShowsWindow() {
    test("room photo: a mirror ball shows the glass and the frame of the window as in the photo", [] {
        const float kRadius = 0.01f, kPastEdge = 0.04f;
        World world = *photoRoom();
        world.place(world.add(ball(kRadius, 200).shape()), translation({kCamera.x, kCamera.y, kCamera.z}), kMirror);
        world.finish();
        const float2 low = kCamera.yz + kWindowLowFromCamera + kPastEdge;
        const float2 size = kCamera.yz + kWindowHighFromCamera - kPastEdge - low;
        IndependentDice dice(5);
        int alike = 0;
        double darkest = 1e9, brightest = 0;
        const int kCompared = 400;
        for (int i = 0; i < kCompared; ++i) {
            const float3 share = dice.inBox(1) * 0.5f + 0.5f;
            const float2 place = low + size * vec2(share.x, share.y);
            const float3 toWindow = simd::normalize(vec3(kWindowWallX, place.x, place.y) - kCamera);
            const float3 toEye = simd::normalize(toWindow + 0.8f * dice.direction());
            const float3 outward = simd::normalize(toWindow + toEye);
            const double wanted = luminance(photoAround(toWindow, 1)) * kPictureOverPhoto;
            const double seen = lightFrom(world, kCamera + outward * kRadius + toEye * 0.3f, -toEye, 64).mean();
            darkest = std::min(darkest, wanted);
            brightest = std::max(brightest, wanted);
            alike += std::fabs(seen - wanted) < 0.2 * wanted;
        }
        CHECK_MSG(brightest > 5 * darkest, number(darkest) + " to " + number(brightest));
        CHECK_MSG(alike > 0.75 * kCompared, number(alike) + " of " + number(kCompared) + " directions are alike");
    });
}

void testSeenFromBehindWall() {
    test("room photo: a camera behind a wall still looks into the room", [] {
        const auto world = photoRoom();
        const float3 behindBackWall = vec3(world->room.photoLow.x - 1.5f, 0.1f, 0.5f);
        const double window = lightFrom(*world, behindBackWall, vec3(1, 0, 0), 1).mean();
        const double wallBesideIt = lightFrom(*world, behindBackWall, vec3(1, 0.22f, 0), 1).mean();
        CHECK_MSG(window > 10 * wallBesideIt && wallBesideIt > 0, number(window) + " and " + number(wallBesideIt));
    });
}

}

void testPhotoRoom() {
    testReadsHdr();
    testBoardShadesFloor();
    testKnownColors();
    testSeesPhoto();
    testEmptyFloorLooksLikePhoto();
    testBoardDarkensCard();
    testDarkWithoutLight();
    testMirror();
    testMirrorShowsWindow();
    testSeenFromBehindWall();
}
