// A finished model, in the simple format that computer/headset_model.py writes
// and describes. No Android or OpenGL types here.
#pragma once

#include <array>
#include <cstdint>
#include <filesystem>
#include <optional>
#include <vector>

#include "core.h"

namespace rmscan {

struct ModelPart {
    std::vector<float> positions;  // x, y, z in metres
    std::vector<float> texture;    // u, v from the image's top left
    std::vector<uint32_t> indices;
    std::vector<uint8_t> jpeg;
};
struct Model { std::vector<ModelPart> parts; };

// Returns nothing if the file is damaged.
std::optional<Model> loadModel(const std::filesystem::path& file);

// Where the model stands in the room, and how the controllers change that.
class Placement {
public:
    // Puts the model at real size in front of the person, level with the floor.
    void reset(const Pose& worldFromHead);
    // Holding the grip carries the model along with that hand.
    void grab(const Pose& worldFromHand);
    void carry(const Pose& worldFromHand);
    // Stick from -1 to 1. Turns the model upright, or resizes it between 25% and 800%.
    void turn(double stick, double seconds);
    void resize(double stick, double seconds);

    double scale() const { return scale_; }
    std::array<float, 16> matrix() const;  // world from model, column-major

private:
    Pose worldFromModel_, handFromModel_;
    double scale_ = 1;
};

using Matrix = std::array<float, 16>;  // column-major, as OpenGL expects
Matrix multiply(const Matrix& a, const Matrix& b);
Matrix viewMatrix(const Pose& worldFromEye);
// Tangents of the view angles; left and down are negative.
Matrix projectionMatrix(double left, double right, double up, double down, double nearZ, double farZ);

}  // namespace rmscan
