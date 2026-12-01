#pragma once

#include <memory>

#include <glm/vec3.hpp>

class Texture2D;
class Shader;

class Material
{
public:
    static constexpr int diffuseUnit = 0;
    static constexpr int specularUnit = 1;

    explicit Material(std::shared_ptr<Shader> shader,
                      std::shared_ptr<const Texture2D> diffuseMap = {},
                      std::shared_ptr<const Texture2D> specularMap = {});

    void bind() const;
    Shader& shader() const;
    glm::vec3 tint{1.0f};

private:
    std::shared_ptr<Shader> shader_;
    std::shared_ptr<const Texture2D> diffuseMap_;
    std::shared_ptr<const Texture2D> specularMap_;
};
