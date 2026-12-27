#include "core.h"

#include <algorithm>
#include <cstdio>
#include <fstream>
#include <limits>
#include <sstream>

namespace rmscan {

Quat multiply(const Quat& a, const Quat& b) {
    return {a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
            a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
            a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w,
            a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z};
}

Vec3 rotate(const Quat& q, const Vec3& v) {
    // v + 2w(q x v) + 2 q x (q x v)
    const Vec3 t{2 * (q.y * v.z - q.z * v.y), 2 * (q.z * v.x - q.x * v.z), 2 * (q.x * v.y - q.y * v.x)};
    return {v.x + q.w * t.x + q.y * t.z - q.z * t.y,
            v.y + q.w * t.y + q.z * t.x - q.x * t.z,
            v.z + q.w * t.z + q.x * t.y - q.y * t.x};
}

Pose compose(const Pose& a, const Pose& b) {
    const Vec3 p = rotate(a.orientation, b.position);
    return {{a.position.x + p.x, a.position.y + p.y, a.position.z + p.z},
            multiply(a.orientation, b.orientation)};
}

Intrinsics imageIntrinsics(const RawCalibration& raw) {
    // Crop size is active/k, where k is chosen so that the crop just fits.
    const double scale = std::max(double(raw.imageWidth) / raw.activeWidth,
                                  double(raw.imageHeight) / raw.activeHeight);
    const double cropX = (raw.activeWidth - raw.imageWidth / scale) / 2;
    const double cropY = (raw.activeHeight - raw.imageHeight / scale) / 2;
    return {raw.intrinsics[0] * scale, raw.intrinsics[1] * scale,
            (raw.intrinsics[2] - cropX) * scale, (raw.intrinsics[3] - cropY) * scale};
}

Pose headFromCamera(const RawCalibration& raw) {
    const auto& t = raw.poseTranslation;
    const auto& r = raw.poseRotation;
    return {{t[0], t[1], t[2]}, {-r[0], -r[1], -r[2], r[3]}};
}

std::optional<int64_t> toMonotonic(int64_t sensorNs, bool declaredRealtime,
                                   int64_t monotonicNowNs, int64_t boottimeNowNs) {
    constexpr int64_t kMaxAgeNs = 1'000'000'000;
    for (bool realtime : {declaredRealtime, !declaredRealtime}) {
        const int64_t age = (realtime ? boottimeNowNs : monotonicNowNs) - sensorNs;
        if (age >= 0 && age < kMaxAgeNs) return monotonicNowNs - age;
    }
    return std::nullopt;
}

void copyPlane(const uint8_t* src, int rowStride, int pixelStride, int width, int height,
               std::vector<uint8_t>& dst) {
    dst.resize(size_t(width) * height);
    for (int row = 0; row < height; ++row) {
        const uint8_t* in = src + size_t(row) * rowStride;
        uint8_t* out = dst.data() + size_t(row) * width;
        if (pixelStride == 1) {
            std::copy(in, in + width, out);
        } else {
            for (int col = 0; col < width; ++col) out[col] = in[size_t(col) * pixelStride];
        }
    }
}

std::vector<uint8_t> toRgba(const YuvImage& image) {
    std::vector<uint8_t> rgba(size_t(image.width) * image.height * 4);
    const int chromaWidth = (image.width + 1) / 2;
    const auto clamp = [](int v) { return uint8_t(std::clamp(v, 0, 255)); };
    for (int row = 0; row < image.height; ++row) {
        for (int col = 0; col < image.width; ++col) {
            const size_t c = size_t(row / 2) * chromaWidth + col / 2;
            const int y = image.y[size_t(row) * image.width + col] * 65536 + 32768;
            const int u = image.u[c] - 128, v = image.v[c] - 128;
            uint8_t* out = &rgba[(size_t(row) * image.width + col) * 4];
            out[0] = clamp((y + 91881 * v) >> 16);
            out[1] = clamp((y - 22554 * u - 46802 * v) >> 16);
            out[2] = clamp((y + 116130 * u) >> 16);
            out[3] = 255;
        }
    }
    return rgba;
}

std::pair<size_t, size_t> closestPair(const std::vector<Shot>& left, const std::vector<Shot>& right) {
    std::pair<size_t, size_t> best{0, 0};
    int64_t bestGap = std::numeric_limits<int64_t>::max();
    for (size_t l = 0; l < left.size(); ++l) {
        for (size_t r = 0; r < right.size(); ++r) {
            const int64_t gap = std::abs(left[l].monotonicNs - right[r].monotonicNs);
            if (gap < bestGap) {
                bestGap = gap;
                best = {l, r};
            }
        }
    }
    return best;
}

namespace {

std::string number(double v) {
    char buf[40];
    std::snprintf(buf, sizeof buf, "%.10g", v);
    return buf;
}

template <size_t N>
std::string array(const std::array<double, N>& values) {
    std::string s = "[";
    for (size_t i = 0; i < N; ++i) s += (i ? "," : "") + number(values[i]);
    return s + "]";
}

std::string quoted(const std::string& text) {
    std::string s = "\"";
    for (unsigned char c : text) {
        if (c == '"' || c == '\\') {
            s += '\\';
            s += char(c);
        } else if (c < 0x20) {
            char buf[8];
            std::snprintf(buf, sizeof buf, "\\u%04x", c);
            s += buf;
        } else {
            s += char(c);
        }
    }
    return s + "\"";
}

std::string poseJson(const Pose& p) {
    const auto& t = p.position;
    const auto& q = p.orientation;
    return "{\"position\":" + array<3>({t.x, t.y, t.z}) +
           ",\"orientation_xyzw\":" + array<4>({q.x, q.y, q.z, q.w}) + "}";
}

}  // namespace

std::string sessionJson(const std::string& sessionId, const SessionInfo& info) {
    std::ostringstream o;
    o << "{\n  \"format\": \"rmscan-capture\",\n  \"format_version\": 1,\n"
      << "  \"session_id\": " << quoted(sessionId) << ",\n"
      << "  \"created_utc\": " << quoted(info.createdUtc) << ",\n"
      << "  \"app_version\": " << quoted(info.appVersion) << ",\n"
      << "  \"device_model\": " << quoted(info.deviceModel) << ",\n"
      << "  \"os_build\": " << quoted(info.osBuild) << ",\n"
      << "  \"cameras\": {\n";
    for (int side : {kLeft, kRight}) {
        const RawCalibration& raw = info.cameras[side];
        const Intrinsics k = imageIntrinsics(raw);
        const std::string distortion = raw.distortion ? array(*raw.distortion) : "null";
        o << "    " << quoted(sideName(side)) << ": {\n"
          << "      \"image_width\": " << raw.imageWidth << ",\n"
          << "      \"image_height\": " << raw.imageHeight << ",\n"
          << "      \"fx\": " << number(k.fx) << ", \"fy\": " << number(k.fy)
          << ", \"cx\": " << number(k.cx) << ", \"cy\": " << number(k.cy) << ",\n"
          << "      \"distortion\": " << distortion << ",\n"
          << "      \"head_from_camera\": " << poseJson(headFromCamera(raw)) << ",\n"
          << "      \"raw\": {\n"
          << "        \"camera_id\": " << quoted(raw.cameraId) << ",\n"
          << "        \"lens_intrinsic_calibration\": " << array(raw.intrinsics) << ",\n"
          << "        \"lens_distortion\": " << distortion << ",\n"
          << "        \"lens_pose_translation\": " << array(raw.poseTranslation) << ",\n"
          << "        \"lens_pose_rotation\": " << array(raw.poseRotation) << ",\n"
          << "        \"pre_correction_active_array\": [" << raw.activeWidth << "," << raw.activeHeight << "],\n"
          << "        \"timestamp_source\": " << (raw.timestampIsRealtime ? "\"realtime\"" : "\"unknown\"") << ",\n"
          << "        \"exposure_lock_available\": " << (raw.exposureLockAvailable ? "true" : "false") << ",\n"
          << "        \"white_balance_lock_available\": " << (raw.whiteBalanceLockAvailable ? "true" : "false") << "\n"
          << "      }\n    }" << (side == kLeft ? "," : "") << "\n";
    }
    o << "  }\n}\n";
    return o.str();
}

std::string imagePath(int side, int frame) {
    char name[32];
    std::snprintf(name, sizeof name, "%06d.jpg", frame);
    return std::string("images/") + sideName(side) + "/" + name;
}

std::string frameJson(int frame, const std::array<Shot, 2>& shots, const std::array<RawCalibration, 2>& cameras) {
    std::ostringstream o;
    o << "{\"frame\":" << frame;
    for (int side : {kLeft, kRight}) {
        const Shot& s = shots[side];
        o << ",\"" << sideName(side) << "\":{\"image\":" << quoted(imagePath(side, frame))
          << ",\"sensor_timestamp_ns\":" << s.sensorTimestampNs << ",\"xr_time_ns\":" << s.xrTimeNs
          << ",\"world_from_head\":" << poseJson(s.worldFromHead)
          << ",\"world_from_camera\":" << poseJson(compose(s.worldFromHead, headFromCamera(cameras[side])))
          << "}";
    }
    o << "}";
    return o.str();
}

bool SessionWriter::open(const std::filesystem::path& root, const SessionInfo& info) {
    namespace fs = std::filesystem;
    *this = {};
    std::error_code ec;
    // Two sessions can start within the same second.
    std::string id = info.createdUtc;
    for (int n = 2; fs::exists(root / id, ec); ++n) id = info.createdUtc + "-" + std::to_string(n);
    const fs::path dir = root / id;
    for (int side : {kLeft, kRight}) {
        fs::create_directories(dir / "images" / sideName(side), ec);
        if (ec) return false;
    }
    std::ofstream out(dir / "session.json", std::ios::binary);
    out << sessionJson(id, info);
    out.close();
    if (!out) return false;
    dir_ = dir;
    cameras_ = info.cameras;
    return true;
}

bool SessionWriter::save(const std::array<Shot, 2>& shots, const JpegEncoder& encode) {
    if (!isOpen()) return false;
    const int frame = frames_ + 1;
    for (int side : {kLeft, kRight}) {
        if (!encode(shots[side].image, dir_ / imagePath(side, frame))) return false;
    }
    std::ofstream out(dir_ / "frames.jsonl", std::ios::binary | std::ios::app);
    out << frameJson(frame, shots, cameras_) << "\n";
    out.close();
    if (!out) return false;
    frames_ = frame;
    return true;
}

}  // namespace rmscan
