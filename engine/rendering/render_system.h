#pragma once

#include <entt/entity/fwd.hpp>

#include "render_queue.h"

glm::mat4 entityModelMatrix(const entt::registry& entities, entt::entity entity);
// Appends visible Transform + MeshRenderer entities without issuing GPU commands.
void collectRenderItems(const entt::registry& entities, RenderQueue& queue);
