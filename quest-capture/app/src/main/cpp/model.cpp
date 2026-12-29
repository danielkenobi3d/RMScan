#include "model.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <fstream>

namespace rmscan {
namespace {

constexpr uint32_t kMaxParts = 64, kMaxVertices = 6'000'000, kMaxIndices = 6'000'000, kMaxJpeg = 100'000'000;

Quat inverse(const Quat& q) { return {-q.x, -q.y, -q.z, q.w}; }

Quat aboutY(double angle) { return {0, std::sin(angle / 2), 0, std::cos(angle / 2)}; }

Quat normalized(const Quat& q) {
    const double n = std::sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);
    return {q.x / n, q.y / n, q.z / n, q.w / n};
}

Pose inverse(const Pose& p) {
    const Quat r = inverse(p.orientation);
    const Vec3 t = rotate(r, p.position);
    return {{-t.x, -t.y, -t.z}, r};
}

Matrix toMatrix(const Pose& p, double scale) {
    const Vec3 x = rotate(p.orientation, {scale, 0, 0}), y = rotate(p.orientation, {0, scale, 0}), z = rotate(p.orientation, {0, 0, scale});
    return {float(x.x), float(x.y), float(x.z), 0, float(y.x), float(y.y), float(y.z), 0,
            float(z.x), float(z.y), float(z.z), 0, float(p.position.x), float(p.position.y), float(p.position.z), 1};
}

}  // namespace

std::optional<Model> loadModel(const std::filesystem::path& file) {
    std::ifstream in(file, std::ios::binary | std::ios::ate);
    if (!in) return std::nullopt;
    uint64_t left = uint64_t(in.tellg());
    in.seekg(0);
    // Checks the remaining size first, so a damaged count cannot allocate much.
    const auto read = [&](auto& values, uint64_t count) {
        const uint64_t bytes = count * sizeof(values[0]);
        if (bytes > left) return false;
        left -= bytes;
        values.resize(count);
        return bool(in.read(reinterpret_cast<char*>(values.data()), std::streamsize(bytes)));
    };

    std::vector<uint32_t> header;
    if (!read(header, 3) || std::memcmp(header.data(), "RMSM", 4) != 0 || header[1] != 1 || header[2] == 0 || header[2] > kMaxParts) return std::nullopt;
    Model model;
    for (uint32_t i = 0; i < header[2]; ++i) {
        std::vector<uint32_t> counts;
        if (!read(counts, 3) || counts[0] > kMaxVertices || counts[1] > kMaxIndices || counts[1] % 3 != 0 || counts[2] > kMaxJpeg) return std::nullopt;
        ModelPart& part = model.parts.emplace_back();
        if (!read(part.positions, uint64_t(counts[0]) * 3) || !read(part.texture, uint64_t(counts[0]) * 2) ||
            !read(part.indices, counts[1]) || !read(part.jpeg, counts[2])) return std::nullopt;
        if (std::any_of(part.indices.begin(), part.indices.end(), [&](uint32_t index) { return index >= counts[0]; })) return std::nullopt;
    }
    return left == 0 ? std::optional(std::move(model)) : std::nullopt;
}

void Placement::reset(const Pose& worldFromHead) {
    Vec3 forward = rotate(worldFromHead.orientation, {0, 0, -1});
    double length = std::hypot(forward.x, forward.z);
    if (length < 0.1) {  // looking straight up or down
        forward = rotate(worldFromHead.orientation, {0, forward.y < 0 ? 1.0 : -1.0, 0});
        length = std::hypot(forward.x, forward.z);
    }
    const double x = forward.x / length, z = forward.z / length;
    constexpr double kDistance = 0.55, kBelowEyes = 0.35;
    const Vec3& head = worldFromHead.position;
    worldFromModel_ = {{head.x + kDistance * x, head.y - kBelowEyes, head.z + kDistance * z}, aboutY(std::atan2(-x, -z))};
    scale_ = 1;
}

void Placement::grab(const Pose& worldFromHand) { handFromModel_ = compose(inverse(worldFromHand), worldFromModel_); }

void Placement::carry(const Pose& worldFromHand) {
    worldFromModel_ = compose(worldFromHand, handFromModel_);
    worldFromModel_.orientation = normalized(worldFromModel_.orientation);
}

void Placement::turn(double stick, double seconds) {
    constexpr double kRadiansPerSecond = 2;
    worldFromModel_.orientation = normalized(multiply(aboutY(stick * kRadiansPerSecond * seconds), worldFromModel_.orientation));
}

void Placement::resize(double stick, double seconds) {
    scale_ = std::clamp(scale_ * std::exp(stick * seconds), 0.25, 8.0);
}

std::array<float, 16> Placement::matrix() const { return toMatrix(worldFromModel_, scale_); }

Matrix multiply(const Matrix& a, const Matrix& b) {
    Matrix out{};
    for (int column = 0; column < 4; ++column) {
        for (int row = 0; row < 4; ++row) {
            for (int k = 0; k < 4; ++k) out[column * 4 + row] += a[k * 4 + row] * b[column * 4 + k];
        }
    }
    return out;
}

Matrix viewMatrix(const Pose& worldFromEye) { return toMatrix(inverse(worldFromEye), 1); }

Matrix projectionMatrix(double left, double right, double up, double down, double nearZ, double farZ) {
    Matrix m{};
    m[0] = float(2 / (right - left));
    m[5] = float(2 / (up - down));
    m[8] = float((right + left) / (right - left));
    m[9] = float((up + down) / (up - down));
    m[10] = float(-(farZ + nearZ) / (farZ - nearZ));
    m[11] = -1;
    m[14] = float(-2 * farZ * nearZ / (farZ - nearZ));
    return m;
}

}  // namespace rmscan
