// Runs on a computer: see README.md.
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <iterator>

#include "../app/src/main/cpp/core.h"
#include "../app/src/main/cpp/status_text.h"

using namespace rmscan;

#define CHECK(condition) \
    do { if (!(condition)) { std::cerr << __FILE__ << ":" << __LINE__ << ": " #condition "\n"; std::exit(1); } } while (0)

static bool near(double a, double b, double tolerance = 1e-6) { return std::abs(a - b) < tolerance; }

// Rotation, intrinsics and array size as logged on a Quest 3 in
// https://github.com/samaust/openftgs-xr/issues/687. Translation is made up.
static RawCalibration quest3(int width, int height) {
    RawCalibration raw;
    raw.cameraId = "50";
    raw.poseTranslation = {-0.032, -0.017, -0.063};
    raw.poseRotation = {-0.99520564, 0.00487376, -0.0011126493, 0.09767685};
    raw.intrinsics = {1172.5563, 1172.5563, 865.8094, 864.4325, 0};
    raw.activeWidth = raw.activeHeight = 1728;
    raw.imageWidth = width;
    raw.imageHeight = height;
    return raw;
}

static void testCalibration() {
    const Pose head = headFromCamera(quest3(1280, 960));
    const Vec3 right = rotate(head.orientation, {1, 0, 0});
    const Vec3 down = rotate(head.orientation, {0, 1, 0});
    const Vec3 forward = rotate(head.orientation, {0, 0, 1});
    CHECK(right.x > 0.99);
    CHECK(down.y < -0.97);
    CHECK(forward.z < -0.97);
    CHECK(forward.y < -0.1);  // the lenses point slightly down

    const Intrinsics full = imageIntrinsics(quest3(1728, 1728));
    CHECK(near(full.fx, 1172.5563) && near(full.cy, 864.4325));

    // 4:3 keeps the full width and crops 216 rows at the top and bottom.
    const Intrinsics k = imageIntrinsics(quest3(1280, 960));
    const double s = 1280.0 / 1728;
    CHECK(near(k.fx, 1172.5563 * s) && near(k.cx, 865.8094 * s) && near(k.cy, (864.4325 - 216) * s));
    // The same log lists the field of view for this stream.
    CHECK(near(std::atan(k.cx / k.fx), 0.6360323, 1e-5));
    CHECK(near(std::atan((1280 - k.cx) / k.fx), 0.6340320, 1e-5));
    CHECK(near(std::atan(k.cy / k.fy), 0.5051493, 1e-5));
}

static void testPoses() {
    const double h = std::sqrt(0.5);
    const Pose a{{1, 2, 3}, {0, h, 0, h}};  // 90 degrees about y
    const Pose ab = compose(a, {{0, 0, -1}, {h, 0, 0, h}});
    CHECK(near(ab.position.x, 0) && near(ab.position.y, 2) && near(ab.position.z, 3));
    const Vec3 v = rotate(ab.orientation, {0, 1, 0});  // y to z, then z to x
    CHECK(near(v.x, 1) && near(v.y, 0) && near(v.z, 0));
}

static void testClock() {
    const int64_t ms = 1'000'000, monotonic = 100'000 * ms, boottime = 500'000 * ms;
    CHECK(toMonotonic(monotonic - 30 * ms, false, monotonic, boottime) == monotonic - 30 * ms);
    CHECK(toMonotonic(boottime - 30 * ms, true, monotonic, boottime) == monotonic - 30 * ms);
    CHECK(toMonotonic(boottime - 30 * ms, false, monotonic, boottime) == monotonic - 30 * ms);  // wrong declaration
    CHECK(!toMonotonic(12345, false, monotonic, boottime));
}

static void testImages() {
    // 4x2 image with padded rows and interleaved chroma.
    const uint8_t luma[] = {76, 76, 150, 150, 0, 0, 76, 76, 150, 150, 0, 0};
    const uint8_t chroma[] = {85, 255, 44, 21};
    YuvImage image{4, 2, {}, {}, {}};
    copyPlane(luma, 6, 1, 4, 2, image.y);
    copyPlane(chroma, 6, 2, 2, 1, image.u);
    copyPlane(chroma + 1, 6, 2, 2, 1, image.v);
    CHECK((image.u == std::vector<uint8_t>{85, 44}) && (image.v == std::vector<uint8_t>{255, 21}));
    const auto rgba = toRgba(image);
    CHECK(rgba[0] > 250 && rgba[1] < 5 && rgba[2] < 5);     // red
    CHECK(rgba[8] < 5 && rgba[9] > 250 && rgba[10] < 5);    // green
    CHECK(rgba.size() == 32 && rgba[31] == 255);

    std::vector<Shot> left(3), right(3);
    for (int i = 0; i < 3; ++i) {
        left[i].monotonicNs = 100 + 33 * i;
        right[i].monotonicNs = 131 + 33 * i;
    }
    CHECK(closestPair(left, right) == std::make_pair(size_t(1), size_t(0)));
}

static void testWriter(const std::filesystem::path& root) {
    SessionInfo info;
    info.createdUtc = "20260131T120000Z";
    info.appVersion = "test";
    info.deviceModel = "Quest \"3\"";
    info.cameras = {quest3(1280, 1280), quest3(1280, 1280)};
    info.cameras[kRight].poseTranslation[0] = 0.032;
    info.cameras[kRight].distortion = {0.1, 0, 0, 0, 0};

    bool succeed = true;
    const JpegEncoder encode = [&](const YuvImage&, const std::filesystem::path& path) {
        std::ofstream(path) << "jpeg";
        return succeed;
    };
    std::array<Shot, 2> shots;
    shots[kLeft].sensorTimestampNs = 1234567890123456789;  // must not be rounded
    SessionWriter writer;
    CHECK(writer.open(root, info) && writer.save(shots, encode));
    succeed = false;
    CHECK(!writer.save(shots, encode) && writer.frameCount() == 1);
    succeed = true;
    CHECK(writer.save(shots, encode) && writer.frameCount() == 2);
    CHECK(writer.open(root, info) && writer.directory().filename() == "20260131T120000Z-2");
    CHECK(std::filesystem::exists(root / "20260131T120000Z" / imagePath(kRight, 2)));
}

static void writeStatusPreview(const std::filesystem::path& path) {
    const auto rgba = drawStatus("ABCDEFGHIJKLMNOPQRSTUVWXYZ", "0123456789 .,:!/-%", "GRIP: MOVE  STICK: TURN/SIZE");
    std::ofstream out(path, std::ios::binary);
    out << "P6 " << kStatusWidth << " " << kStatusHeight << " 255\n";
    for (int y = kStatusHeight - 1; y >= 0; --y)
        for (int x = 0; x < kStatusWidth; ++x) out.write(reinterpret_cast<const char*>(&rgba[size_t(y * kStatusWidth + x) * 4]), 3);
}

int main(int argc, char** argv) {
    if (argc != 2) {
        std::cerr << "usage: core_test <empty output folder>\n";
        return 2;
    }
    const std::filesystem::path out = argv[1];
    testCalibration();
    testPoses();
    testClock();
    testImages();
    testWriter(out);
    writeStatusPreview(out / "status.ppm");
    std::cout << "All tests passed\n";
}
