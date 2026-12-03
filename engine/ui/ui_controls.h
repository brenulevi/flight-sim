#pragma once

#include <optional>
#include <utility>

#include <glm/vec2.hpp>
#include <glm/vector_relational.hpp>

struct UiRect
{
    glm::vec2 position{0};
    glm::vec2 size{0};

    bool contains(glm::vec2 point) const
    {
        return glm::all(glm::greaterThanEqual(point, position)) && glm::all(glm::lessThan(point, position + size));
    }
};

// A pointer click activates the control that received the press if it also receives the release.
template <class Id>
class UiClick
{
public:
    void press(Id target) { target_ = target; }
    bool release(Id target) { return std::exchange(target_, std::nullopt) == target; }
    void cancel() { target_.reset(); }

private:
    std::optional<Id> target_;
};
