#include "targets.h"

#include "../gl_tools.h"

namespace studio {

unsigned int makeTexture(int width, int height, const TextureFormat& format, GLint filter) {
    unsigned int texture;
    glGenTextures(1, &texture);
    glBindTexture(GL_TEXTURE_2D, texture);
    glTexImage2D(GL_TEXTURE_2D, 0, format.internal, width, height, 0, format.layout, format.type, nullptr);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, filter);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, filter == GL_NEAREST ? GL_NEAREST : GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    return texture;
}

Target makeTarget(int width, int height, const std::vector<unsigned int>& colorTextures, unsigned int depthTexture) {
    Target target{0, width, height};
    glGenFramebuffers(1, &target.framebuffer);
    glBindFramebuffer(GL_FRAMEBUFFER, target.framebuffer);
    std::vector<GLenum> buffers;
    for (size_t i = 0; i < colorTextures.size(); ++i) {
        buffers.push_back(GL_COLOR_ATTACHMENT0 + static_cast<GLenum>(i));
        glFramebufferTexture2D(GL_FRAMEBUFFER, buffers.back(), GL_TEXTURE_2D, colorTextures[i], 0);
    }
    if (depthTexture) glFramebufferTexture2D(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_TEXTURE_2D, depthTexture, 0);
    if (buffers.empty()) {
        glDrawBuffer(GL_NONE);
        glReadBuffer(GL_NONE);
    } else {
        glDrawBuffers(static_cast<int>(buffers.size()), buffers.data());
    }
    return target;
}

TextureTarget makeColorTarget(int width, int height, const TextureFormat& format, GLint filter) {
    const unsigned int texture = makeTexture(width, height, format, filter);
    return {makeTarget(width, height, {texture}, 0), texture};
}

void generateMipmaps(unsigned int texture) {
    glActiveTexture(GL_TEXTURE0);
    glBindTexture(GL_TEXTURE_2D, texture);
    glGenerateMipmap(GL_TEXTURE_2D);
}

void deleteTextureTarget(TextureTarget& target) {
    glDeleteFramebuffers(1, &target.target.framebuffer);
    glDeleteTextures(1, &target.texture);
    target = {};
}

void drawInto(const Target& target) {
    glBindFramebuffer(GL_FRAMEBUFFER, target.framebuffer);
    glViewport(0, 0, target.width, target.height);
}

void useTexture(unsigned int program, const char* name, int unit, unsigned int texture) {
    glActiveTexture(GL_TEXTURE0 + unit);
    glBindTexture(GL_TEXTURE_2D, texture);
    setInteger(program, name, unit);
}

void setPair(unsigned int program, const char* name, double x, double y) {
    glUniform2f(glGetUniformLocation(program, name), static_cast<float>(x), static_cast<float>(y));
}

}
