#include "photo_room_tests.h"

#include "pathtracer/hdr_file.h"
#include "pathtracer_testing.h"

namespace {

const double kCameraAboveFloor = 1.557;
const double kWindowColumn = 1247;
const float3 kCamera = vec3(0.09f, 0, static_cast<float>(kFloorOfPhotoRoom + kCameraAboveFloor));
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

void addQuad(World& world, float3 a, float3 b, float3 c, float3 d, const Look& look) {
    TriangleSoup quad;
    quad.addQuad(a, b, c, d);
    world.place(world.add(quad.shape()), Mat4(), look);
}

void addCardAtTableHeight(World& world, const Look& look) {
    addQuad(world, vec3(0.04f, -0.05f, 0), vec3(0.14f, -0.05f, 0), vec3(0.14f, 0.05f, 0), vec3(0.04f, 0.05f, 0), look);
}

const float3 kAboveCard = vec3(0.09f, 0, 0.2f);

void testSeesPhoto() {
    test("room photo: from where it was taken it looks as it was, with its left on the left", [] {
        const auto world = photoRoom();
        IndependentDice dice(1);
        int compared = 0, alike = 0;
        while (compared < 2000) {
            const float3 direction = dice.direction();
            if (direction.z < -0.4f) continue;
            const double wanted = luminance(photoAround(direction, 1)) * world->room.photoBrightness;
            const double seen = lightFrom(*world, kCamera, direction, 1).mean();
            ++compared;
            alike += std::fabs(seen - wanted) < 0.1 * wanted;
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
            const double wanted = luminance(photoAround(toward, 0)) * world->room.photoBrightness;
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
            const float x = world.room.photoHigh.x - 0.02f;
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
        for (int i = 0; i < 2000; ++i) sum += lightFrom(world, kCamera, dice.direction(), 1).mean();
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
            const double wanted = luminance(photoAround(mirrored, 2)) * world.room.photoBrightness;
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
        const Room& room = world.room;
        const float2 low = room.photoWindowLow + kPastEdge, size = room.photoWindowHigh - kPastEdge - low;
        IndependentDice dice(5);
        int alike = 0;
        double darkest = 1e9, brightest = 0;
        const int kCompared = 400;
        for (int i = 0; i < kCompared; ++i) {
            const float3 share = dice.inBox(1) * 0.5f + 0.5f;
            const float2 place = low + size * vec2(share.x, share.y);
            const float3 toWindow = simd::normalize(vec3(room.photoHigh.x, place.x, place.y) - kCamera);
            const float3 toEye = simd::normalize(toWindow + 0.8f * dice.direction());
            const float3 outward = simd::normalize(toWindow + toEye);
            const double wanted = luminance(photoAround(toWindow, 1)) * room.photoBrightness;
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
    testSeesPhoto();
    testEmptyFloorLooksLikePhoto();
    testBoardDarkensCard();
    testDarkWithoutLight();
    testMirror();
    testMirrorShowsWindow();
    testSeenFromBehindWall();
}
