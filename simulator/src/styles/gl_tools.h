#pragma once

#include <string>

#include <OpenGL/gl3.h>

#include "../math3d.h"
#include "../scene.h"

const unsigned int kWindowFramebuffer = 0;  // Multisampled, so glBlitFramebuffer() cannot copy a picture into it.

unsigned int linkProgram(const std::string& vertexSource, const std::string& fragmentSource, std::string& error);

void setMatrix(unsigned int program, const char* name, const Mat4& matrix);
void setVector(unsigned int program, const char* name, Vec3 v);
void setPair(unsigned int program, const char* name, double x, double y);
void setNumber(unsigned int program, const char* name, double value);
void setInteger(unsigned int program, const char* name, int value);

void resetState();

struct Camera {
    Mat4 view, projection;
    Vec3 right, up, forward;
    double tanHalfWidth, tanHalfHeight;
};
Camera cameraOf(const SceneView& scene, int width, int height, double near, double far);
