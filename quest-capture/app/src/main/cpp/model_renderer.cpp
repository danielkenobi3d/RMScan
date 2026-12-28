#include "model_renderer.h"

namespace rmscan {
namespace {

constexpr const char* kVertexShader = R"(#version 300 es
uniform mat4 clipFromModel;
layout(location = 0) in vec3 position;
layout(location = 1) in vec2 texture0;
out vec2 uv;
void main() {
    uv = texture0;
    gl_Position = clipFromModel * vec4(position, 1.0);
}
)";

// Unlit, because the photos already contain the light on the object.
constexpr const char* kFragmentShader = R"(#version 300 es
precision mediump float;
uniform sampler2D colour;
in highp vec2 uv;
out vec4 result;
void main() { result = vec4(texture(colour, uv).rgb, 1.0); }
)";

GLuint compile(GLenum type, const char* source) {
    const GLuint shader = glCreateShader(type);
    glShaderSource(shader, 1, &source, nullptr);
    glCompileShader(shader);
    return shader;
}

}  // namespace

bool ModelRenderer::init(bool srgbTarget) {
    srgb_ = srgbTarget;
    const GLuint vertex = compile(GL_VERTEX_SHADER, kVertexShader), fragment = compile(GL_FRAGMENT_SHADER, kFragmentShader);
    program_ = glCreateProgram();
    glAttachShader(program_, vertex);
    glAttachShader(program_, fragment);
    glLinkProgram(program_);
    glDeleteShader(vertex);
    glDeleteShader(fragment);
    GLint linked = GL_FALSE;
    glGetProgramiv(program_, GL_LINK_STATUS, &linked);
    matrixLocation_ = glGetUniformLocation(program_, "clipFromModel");
    return linked == GL_TRUE;
}

void ModelRenderer::clear() {
    for (Part& part : parts_) {
        glDeleteVertexArrays(1, &part.vertexArray);
        glDeleteBuffers(3, part.buffers);
        glDeleteTextures(1, &part.texture);
    }
    parts_.clear();
}

bool ModelRenderer::upload(const Model& model, const JpegDecoder& decode) {
    clear();
    while (glGetError() != GL_NO_ERROR) {}
    for (const ModelPart& source : model.parts) {
        const std::optional<Rgba> image = decode(source.jpeg);
        if (!image) {
            clear();
            return false;
        }
        Part& part = parts_.emplace_back();
        part.count = GLsizei(source.indices.size());
        glGenVertexArrays(1, &part.vertexArray);
        glGenBuffers(3, part.buffers);
        glGenTextures(1, &part.texture);

        glBindVertexArray(part.vertexArray);
        glBindBuffer(GL_ARRAY_BUFFER, part.buffers[0]);
        glBufferData(GL_ARRAY_BUFFER, GLsizeiptr(source.positions.size() * sizeof(float)), source.positions.data(), GL_STATIC_DRAW);
        glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 0, nullptr);
        glEnableVertexAttribArray(0);
        glBindBuffer(GL_ARRAY_BUFFER, part.buffers[1]);
        glBufferData(GL_ARRAY_BUFFER, GLsizeiptr(source.texture.size() * sizeof(float)), source.texture.data(), GL_STATIC_DRAW);
        glVertexAttribPointer(1, 2, GL_FLOAT, GL_FALSE, 0, nullptr);
        glEnableVertexAttribArray(1);
        glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, part.buffers[2]);
        glBufferData(GL_ELEMENT_ARRAY_BUFFER, GLsizeiptr(source.indices.size() * sizeof(uint32_t)), source.indices.data(), GL_STATIC_DRAW);
        glBindVertexArray(0);

        glBindTexture(GL_TEXTURE_2D, part.texture);
        glTexImage2D(GL_TEXTURE_2D, 0, srgb_ ? GL_SRGB8_ALPHA8 : GL_RGBA8, image->width, image->height, 0, GL_RGBA, GL_UNSIGNED_BYTE,
                     image->pixels.data());
        glGenerateMipmap(GL_TEXTURE_2D);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR_MIPMAP_LINEAR);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
        glBindTexture(GL_TEXTURE_2D, 0);
    }
    if (glGetError() == GL_NO_ERROR) return true;
    clear();
    return false;
}

void ModelRenderer::draw(int width, int height, const Matrix& clipFromModel) const {
    glViewport(0, 0, width, height);
    glClearColor(0, 0, 0, 0);
    glEnable(GL_DEPTH_TEST);
    glDepthMask(GL_TRUE);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    glDisable(GL_CULL_FACE);  // scans are open at the bottom, so the inside can be seen
    glUseProgram(program_);
    glUniformMatrix4fv(matrixLocation_, 1, GL_FALSE, clipFromModel.data());
    for (const Part& part : parts_) {
        glBindVertexArray(part.vertexArray);
        glBindTexture(GL_TEXTURE_2D, part.texture);
        glDrawElements(GL_TRIANGLES, part.count, GL_UNSIGNED_INT, nullptr);
    }
    glBindVertexArray(0);
    glBindTexture(GL_TEXTURE_2D, 0);
}

}  // namespace rmscan
