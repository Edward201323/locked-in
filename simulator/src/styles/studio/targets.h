#pragma once

#include <vector>

#include <OpenGL/gl3.h>

namespace studio {

struct TextureFormat {
    GLint internal;
    GLenum layout, type;
};

const TextureFormat kHdrColor{GL_RGBA16F, GL_RGBA, GL_FLOAT};
const TextureFormat kHdrGray{GL_R16F, GL_RED, GL_FLOAT};
const TextureFormat kByteColor{GL_RGBA8, GL_RGBA, GL_UNSIGNED_BYTE};
const TextureFormat kPackedNormal{GL_RGB10_A2, GL_RGBA, GL_UNSIGNED_INT_2_10_10_10_REV};
const TextureFormat kShadowDepth{GL_DEPTH_COMPONENT16, GL_DEPTH_COMPONENT, GL_FLOAT};
const TextureFormat kExactDepth{GL_DEPTH_COMPONENT32F, GL_DEPTH_COMPONENT, GL_FLOAT};

struct Target {
    unsigned int framebuffer = 0;
    int width = 0;
    int height = 0;
};

struct TextureTarget {
    Target target;
    unsigned int texture = 0;
};

unsigned int makeTexture(int width, int height, const TextureFormat& format, GLint filter);
Target makeTarget(int width, int height, const std::vector<unsigned int>& colorTextures, unsigned int depthTexture);
TextureTarget makeColorTarget(int width, int height, const TextureFormat& format, GLint filter);
void generateMipmaps(unsigned int texture);
void deleteTextureTarget(TextureTarget& target);

void drawInto(const Target& target);
void useTexture(unsigned int program, const char* name, int unit, unsigned int texture);
void setPair(unsigned int program, const char* name, double x, double y);

}
