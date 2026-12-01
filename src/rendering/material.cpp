#include "material.h"

#include <stdexcept>
#include <utility>

#include "texture_2d.h"

Material::Material(std::shared_ptr<const Texture2D> diffuseMap, std::shared_ptr<const Texture2D> specularMap)
    : diffuseMap_(std::move(diffuseMap)), specularMap_(std::move(specularMap))
{
    if (!diffuseMap_ || !specularMap_)
    {
        throw std::invalid_argument("Material requires a diffuse map and a specular map");
    }
}

void Material::bind() const
{
    diffuseMap_->bind(diffuseUnit);
    specularMap_->bind(specularUnit);
}
