// Checks the model reader and the placement maths, and draws a model to an image:
//   model_test MODEL.rmm TEXTURE.rgba WIDTH HEIGHT OUTPUT.ppm
// TEXTURE.rgba is the decoded texture, because the headset's JPEG decoder is part of Android.
#include <EGL/egl.h>

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iterator>

#include "../app/src/main/cpp/model_renderer.h"

using namespace rmscan;

#define CHECK(condition) \
    do { if (!(condition)) { std::fprintf(stderr, "line %d: %s\n", __LINE__, #condition); std::exit(1); } } while (0)

namespace {

std::array<double, 3> apply(const Matrix& m, double x, double y, double z) {
    std::array<double, 4> r{};
    for (int i = 0; i < 4; ++i) r[i] = m[i] * x + m[4 + i] * y + m[8 + i] * z + m[12 + i];
    return {r[0] / r[3], r[1] / r[3], r[2] / r[3]};
}
bool near(const std::array<double, 3>& a, double x, double y, double z) {
    return std::abs(a[0] - x) + std::abs(a[1] - y) + std::abs(a[2] - z) < 1e-5;
}

void testDamagedFiles(const char* path) {
    std::ifstream in(path, std::ios::binary);
    const std::vector<char> good{std::istreambuf_iterator<char>(in), {}};
    const auto damaged = [&](size_t size, size_t offset, uint32_t value) {
        std::vector<char> bytes(good.begin(), good.begin() + long(size));
        std::memcpy(&bytes[offset], &value, 4);
        std::ofstream("damaged.rmm", std::ios::binary).write(bytes.data(), long(bytes.size()));
        return !loadModel("damaged.rmm");
    };
    uint32_t vertices;
    std::memcpy(&vertices, &good[12], 4);
    CHECK(damaged(good.size() / 2, 0, 0x4D534D52));  // cut off ("RMSM" unchanged)
    CHECK(damaged(good.size(), 0, 0));
    CHECK(damaged(good.size(), 8, 0xFFFFFFFF));      // parts
    CHECK(damaged(good.size(), 12, 0xFFFFFFFF));     // vertices
    CHECK(damaged(good.size(), 16, 0xFFFFFFFF));     // indices
    CHECK(damaged(good.size(), 24 + size_t(vertices) * 20, vertices));  // an index past the end
    std::filesystem::remove("damaged.rmm");
    CHECK(!loadModel("missing.rmm"));
}

void testPlacement() {
    Placement p;
    const double h = std::sqrt(0.5);
    const Pose head{{1, 1.6, 2}, {0, h, 0, h}};  // turned left, so looking along -x
    p.reset(head);
    CHECK(near(apply(p.matrix(), 0, 0, 0), 0.45, 1.25, 2));
    CHECK(near(apply(p.matrix(), 0, 0, 1), 1.45, 1.25, 2));  // its front faces the person

    // The model follows the hand that holds it, also when the hand turns.
    p.grab({{0, 1, 0}, {}});
    p.carry({{0, 1.5, 0}, {}});
    CHECK(near(apply(p.matrix(), 0, 0, 0), 0.45, 1.75, 2));
    p.carry({{0, 1, 0}, {0, 1, 0, 0}});  // half a turn around the hand
    CHECK(near(apply(p.matrix(), 0, 0, 0), -0.45, 1.25, -2));

    p.reset(head);
    p.resize(1, std::log(2));
    CHECK(near(apply(p.matrix(), 0, 0, 1), 2.45, 1.25, 2));
    p.resize(1, 100);
    CHECK(p.scale() == 8);
    p.reset({{0, 0, 0}, {-h, 0, 0, h}});  // looking straight down
    CHECK(near(apply(p.matrix(), 0, 0, 0), 0, -0.35, -0.55));

    // Straight ahead is the middle of the image, the view's edge is the image's edge.
    const Matrix clip = multiply(projectionMatrix(-1, 1, 1, -1, 0.05, 50), viewMatrix({{0, 0, 1}, {}}));
    CHECK(near(apply(clip, 0, 0, 0.95), 0, 0, -1));
    CHECK(std::abs(apply(clip, 1, 0, 0)[0] - 1) < 1e-5 && std::abs(apply(clip, 0, 1, 0)[1] - 1) < 1e-5);
}

void draw(const Model& model, const char* texturePath, int textureWidth, int textureHeight, const char* output) {
    const EGLDisplay display = eglGetDisplay(EGL_DEFAULT_DISPLAY);
    CHECK(eglInitialize(display, nullptr, nullptr));
    eglBindAPI(EGL_OPENGL_ES_API);
    const EGLint wanted[] = {EGL_RENDERABLE_TYPE, EGL_OPENGL_ES3_BIT, EGL_SURFACE_TYPE, EGL_PBUFFER_BIT, EGL_NONE};
    EGLConfig config;
    EGLint count = 0;
    CHECK(eglChooseConfig(display, wanted, &config, 1, &count) && count == 1);
    const EGLint version[] = {EGL_CONTEXT_CLIENT_VERSION, 3, EGL_NONE}, size[] = {EGL_WIDTH, 16, EGL_HEIGHT, 16, EGL_NONE};
    const EGLSurface surface = eglCreatePbufferSurface(display, config, size);
    CHECK(eglMakeCurrent(display, surface, surface, eglCreateContext(display, config, EGL_NO_CONTEXT, version)));

    constexpr int kSize = 800;
    GLuint framebuffer, colour, depth;
    glGenTextures(1, &colour);
    glBindTexture(GL_TEXTURE_2D, colour);
    glTexStorage2D(GL_TEXTURE_2D, 1, GL_SRGB8_ALPHA8, kSize, kSize);
    glGenRenderbuffers(1, &depth);
    glBindRenderbuffer(GL_RENDERBUFFER, depth);
    glRenderbufferStorage(GL_RENDERBUFFER, GL_DEPTH_COMPONENT24, kSize, kSize);
    glGenFramebuffers(1, &framebuffer);
    glBindFramebuffer(GL_FRAMEBUFFER, framebuffer);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, colour, 0);
    glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_RENDERBUFFER, depth);
    CHECK(glCheckFramebufferStatus(GL_FRAMEBUFFER) == GL_FRAMEBUFFER_COMPLETE);

    ModelRenderer renderer;
    CHECK(renderer.init(true));
    CHECK(!renderer.upload(model, [](const auto&) { return std::nullopt; }));
    CHECK(renderer.upload(model, [&](const auto&) {
        std::ifstream in(texturePath, std::ios::binary);
        return std::optional(Rgba{textureWidth, textureHeight, {std::istreambuf_iterator<char>(in), {}}});
    }));
    // As the headset draws it: the person looks about 30 degrees down at the model.
    const Pose head{{0, 1.6, 0}, {-0.2588, 0, 0, 0.9659}};
    Placement placement;
    placement.reset(head);
    renderer.draw(kSize, kSize, multiply(multiply(projectionMatrix(-0.35, 0.35, 0.35, -0.35, 0.05, 50), viewMatrix(head)), placement.matrix()));
    std::vector<uint8_t> pixels(size_t(kSize) * kSize * 4);
    glReadPixels(0, 0, kSize, kSize, GL_RGBA, GL_UNSIGNED_BYTE, pixels.data());
    CHECK(glGetError() == GL_NO_ERROR);

    CHECK(pixels[3] == 0);  // passthrough shows around the model
    size_t covered = 0;
    std::ofstream out(output, std::ios::binary);
    out << "P6\n" << kSize << " " << kSize << "\n255\n";
    for (int y = kSize - 1; y >= 0; --y) {
        for (int x = 0; x < kSize; ++x) {
            const uint8_t* p = &pixels[(size_t(y) * kSize + x) * 4];
            covered += p[3] == 255;
            out.write(reinterpret_cast<const char*>(p), 3);
        }
    }
    std::printf("The model covers %.1f%% of the image.\n", covered * 100.0 / (kSize * kSize));
    CHECK(covered > kSize * kSize / 50);
}

}  // namespace

int main(int argc, char** argv) {
    if (argc < 6) return 2;
    testPlacement();
    testDamagedFiles(argv[1]);
    const auto model = loadModel(argv[1]);
    CHECK(model);
    draw(*model, argv[2], std::atoi(argv[3]), std::atoi(argv[4]), argv[5]);
    std::puts("All checks passed.");
}
