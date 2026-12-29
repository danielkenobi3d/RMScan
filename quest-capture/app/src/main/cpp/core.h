// Platform-independent parts of the capture app: calibration maths, clock
// conversion, YUV conversion and the capture folder writer. No Android or
// OpenXR types here, so tests/ can compile and run this on a computer.
#pragma once

#include <array>
#include <cstdint>
#include <filesystem>
#include <functional>
#include <optional>
#include <string>
#include <vector>

namespace rmscan {

struct Vec3 { double x = 0, y = 0, z = 0; };
struct Quat { double x = 0, y = 0, z = 0, w = 1; };
struct Pose { Vec3 position; Quat orientation; };  // a_from_b: p_a = R * p_b + t

Quat multiply(const Quat& a, const Quat& b);
Vec3 rotate(const Quat& q, const Vec3& v);
Pose compose(const Pose& aFromB, const Pose& bFromC);

enum Side { kLeft = 0, kRight = 1 };
inline const char* sideName(int side) { return side == kLeft ? "left" : "right"; }

// Values exactly as Android reports them, plus the stream size we asked for.
struct RawCalibration {
    std::string cameraId;
    std::array<double, 3> poseTranslation{};
    std::array<double, 4> poseRotation{0, 0, 0, 1};  // x, y, z, w
    std::array<double, 5> intrinsics{};              // fx, fy, cx, cy, skew
    std::optional<std::array<double, 5>> distortion; // k1, k2, k3, p1, p2
    int activeWidth = 0, activeHeight = 0;           // pre-correction active array
    bool timestampIsRealtime = false;                // SENSOR_INFO_TIMESTAMP_SOURCE
    bool exposureLockAvailable = false, whiteBalanceLockAvailable = false;
    int imageWidth = 0, imageHeight = 0;
};

struct Intrinsics { double fx = 0, fy = 0, cx = 0, cy = 0; };

// Maps sensor intrinsics to the saved image, assuming Android's rule for output
// streams: the largest centred crop with the output's aspect ratio, then scaled.
Intrinsics imageIntrinsics(const RawCalibration& raw);

// LENS_POSE_ROTATION rotates head axes into camera axes, so invert it. The
// result has camera axes x right, y down, z forward.
Pose headFromCamera(const RawCalibration& raw);

// Converts a camera timestamp to CLOCK_MONOTONIC. Uses the clock the camera
// declares, or the other one if only that gives a plausible image age.
// Returns nothing if neither clock fits.
std::optional<int64_t> toMonotonic(int64_t sensorNs, bool declaredRealtime,
                                   int64_t monotonicNowNs, int64_t boottimeNowNs);

// Tightly packed planar YUV 4:2:0.
struct YuvImage {
    int width = 0, height = 0;
    std::vector<uint8_t> y, u, v;
};
void copyPlane(const uint8_t* src, int rowStride, int pixelStride, int width, int height,
               std::vector<uint8_t>& dst);
std::vector<uint8_t> toRgba(const YuvImage& image);  // BT.601 full range, as in JPEG

struct Shot {
    int64_t sensorTimestampNs = 0;  // as reported by the camera
    int64_t monotonicNs = 0;
    int64_t xrTimeNs = 0;
    Pose worldFromHead;
    YuvImage image;
};

// Indices of the left and right shots closest in time. Both lists must be non-empty.
std::pair<size_t, size_t> closestPair(const std::vector<Shot>& left, const std::vector<Shot>& right);

struct SessionInfo {
    std::string createdUtc;  // 20260131T120000Z, also the folder name
    std::string appVersion, deviceModel, osBuild;
    std::array<RawCalibration, 2> cameras;
};

std::string sessionJson(const std::string& sessionId, const SessionInfo& info);
std::string frameJson(int frame, const std::array<Shot, 2>& shots, const std::array<RawCalibration, 2>& cameras);
std::string imagePath(int side, int frame);  // relative to the session folder

using JpegEncoder = std::function<bool(const YuvImage&, const std::filesystem::path&)>;

// Writes one session folder. Images go first and the frames.jsonl line last, so
// a listed frame always has both images.
class SessionWriter {
public:
    bool open(const std::filesystem::path& root, const SessionInfo& info);
    bool save(const std::array<Shot, 2>& shots, const JpegEncoder& encode);
    bool isOpen() const { return !dir_.empty(); }
    int frameCount() const { return frames_; }
    const std::filesystem::path& directory() const { return dir_; }

private:
    std::filesystem::path dir_;
    std::array<RawCalibration, 2> cameras_;
    int frames_ = 0;
};

}  // namespace rmscan
