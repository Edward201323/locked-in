#include "upload.h"

#include <OpenGL/gl3.h>

namespace studio {

IndexedMesh uploadMesh(const MeshData& mesh) {
    IndexedMesh out;
    if (mesh.indices.empty()) return out;
    out.indexCount = static_cast<int>(mesh.indices.size());
    out.vertexCount = static_cast<int>(mesh.vertices.size()) / mesh.floatsPerVertex;
    glGenVertexArrays(1, &out.vertexArray);
    glGenBuffers(1, &out.vertexBuffer);
    glGenBuffers(1, &out.indexBuffer);
    glBindVertexArray(out.vertexArray);
    glBindBuffer(GL_ARRAY_BUFFER, out.vertexBuffer);
    glBufferData(GL_ARRAY_BUFFER, mesh.vertices.size() * sizeof(float), mesh.vertices.data(), GL_STATIC_DRAW);
    glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, out.indexBuffer);
    glBufferData(GL_ELEMENT_ARRAY_BUFFER, mesh.indices.size() * sizeof(uint32_t), mesh.indices.data(), GL_STATIC_DRAW);
    const int stride = mesh.floatsPerVertex * static_cast<int>(sizeof(float));
    for (int i = 0; i < mesh.floatsPerVertex / 3; ++i) {
        glEnableVertexAttribArray(i);
        glVertexAttribPointer(i, 3, GL_FLOAT, GL_FALSE, stride, reinterpret_cast<void*>(i * 3 * sizeof(float)));
    }
    glBindVertexArray(0);
    return out;
}

void deleteMesh(IndexedMesh& mesh) {
    glDeleteVertexArrays(1, &mesh.vertexArray);
    for (const unsigned int buffer : {mesh.vertexBuffer, mesh.indexBuffer, mesh.opennessBuffer}) {
        glDeleteBuffers(1, &buffer);
    }
    mesh = {};
}

}
