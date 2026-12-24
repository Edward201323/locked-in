#pragma once

#include <string>

#include <OpenGL/gl3.h>

#include "../math3d.h"
#include "../scene.h"

// Small OpenGL helpers the styles share. A style is free not to use them.

unsigned int linkProgram(const std::string& vertexSource, const std::string& fragmentSource, std::string& error);

void setMatrix(unsigned int program, const char* name, const Mat4& matrix);
void setVector(unsigned int program, const char* name, Vec3 v);
void setNumber(unsigned int program, const char* name, double value);
void setInteger(unsigned int program, const char* name, int value);

void drawMesh(const SceneMesh& mesh);

// The state every render() starts from: framebuffer 0, depth test and writes on, multisampling on, everything else off,
// no program, vertex array or sampler bound, texture unit 0 active.
void resetState();

// The camera of `scene`. near and far only change the depth range, never where a point lands on the screen.
struct Camera {
    Mat4 view, projection;
    Vec3 right, up, forward;
    double reachX, reachY;
};
Camera cameraOf(const Scene& scene, int width, int height, double near, double far);
