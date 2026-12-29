// Draws a model with OpenGL ES 3. No OpenXR types here, so tests/ can draw to an image.
#pragma once

#include <GLES3/gl3.h>

#include <functional>
#include <optional>
#include <vector>

#include "model.h"

namespace rmscan {

struct Rgba { int width = 0, height = 0; std::vector<uint8_t> pixels; };  // top row first
using JpegDecoder = std::function<std::optional<Rgba>(const std::vector<uint8_t>& jpeg)>;

class ModelRenderer {
public:
    // srgbTarget: the images drawn to have an sRGB format.
    bool init(bool srgbTarget);
    // Replaces the model on the GPU. Returns false if it cannot be shown.
    bool upload(const Model& model, const JpegDecoder& decode);
    // Clears the bound framebuffer to transparent and draws the model.
    void draw(int width, int height, const Matrix& clipFromModel) const;
    void clear();

private:
    struct Part { GLuint vertexArray = 0, buffers[3] = {}, texture = 0; GLsizei count = 0; };

    std::vector<Part> parts_;
    GLuint program_ = 0;
    GLint matrixLocation_ = -1;
    bool srgb_ = false;
};

}  // namespace rmscan
