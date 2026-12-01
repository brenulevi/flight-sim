#include "material.h"

#include <stdexcept>
#include <utility>

#include "texture_2d.h"
#include "shader.h"

Material::Material(std::shared_ptr<Shader> shader, std::shared_ptr<const Texture2D> diffuseMap,
                   std::shared_ptr<const Texture2D> specularMap)
    : shader_(std::move(shader)), diffuseMap_(std::move(diffuseMap)), specularMap_(std::move(specularMap))
{
    if (!shader_ || static_cast<bool>(diffuseMap_) != static_cast<bool>(specularMap_))
    {
        throw std::invalid_argument("Material requires a shader and either both texture maps or neither");
    }
    if (!diffuseMap_ && (shader_->hasUniform("diffuseMap") || shader_->hasUniform("specularMap")))
        throw std::invalid_argument("Textured material shader requires texture maps");
}

void Material::bind() const
{
    shader_->use();
    if (shader_->hasUniform("materialTint")) shader_->setVec3("materialTint", tint);
    if (diffuseMap_)
    {
        diffuseMap_->bind(diffuseUnit);
        specularMap_->bind(specularUnit);
        if (shader_->hasUniform("diffuseMap")) shader_->setInt("diffuseMap", diffuseUnit);
        if (shader_->hasUniform("specularMap")) shader_->setInt("specularMap", specularUnit);
    }
}

Shader& Material::shader() const { return *shader_; }
