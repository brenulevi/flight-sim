#pragma once

#include <memory>

class Texture2D;

class Material
{
public:
    static constexpr int diffuseUnit = 0;
    static constexpr int specularUnit = 1;

    Material(std::shared_ptr<const Texture2D> diffuseMap, std::shared_ptr<const Texture2D> specularMap);

    void bind() const;

private:
    std::shared_ptr<const Texture2D> diffuseMap_;
    std::shared_ptr<const Texture2D> specularMap_;
};
