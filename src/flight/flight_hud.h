#pragma once

#include <vector>

#include <glm/gtc/quaternion.hpp>
#include <glm/vec2.hpp>
#include <glm/vec4.hpp>

#include "rendering/shader.h"
#include "rendering/vertex_array.h"
#include "rendering/vertex_buffer.h"

struct Aircraft;

class FlightHud
{
public:
    FlightHud();
    void draw(const glm::mat4& viewProjection, int width, int height, const Aircraft& aircraft,
              const glm::quat& orientation, float altitudeAgl);

private:
    struct Vertex
    {
        glm::vec2 position;
        glm::vec4 color;
    };
    struct Geometry;
    void drawVertices(glm::vec2 canvas);

    Shader shader_;
    VertexBuffer buffer_;
    VertexArray array_;
    std::vector<Vertex> vertices_;
};
