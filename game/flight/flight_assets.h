#pragma once
#include <memory>
class Mesh;
class Material;
std::shared_ptr<const Mesh> createPhysicsCube(float halfSize);
std::shared_ptr<Material> createFlightMaterial();
