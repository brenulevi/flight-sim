#include "aircraft_crush.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <functional>
#include <limits>
#include <map>
#include <glm/geometric.hpp>
#include <glm/gtc/quaternion.hpp>

#include "terrain/terrain.h"

namespace
{
    constexpr float cell = AirplaneMesh::voxelSize;
    // A voxel resting on the ground has its center half a cell above the surface.
    constexpr float probe = 0.6f * cell;
    constexpr float gravity = 9.81f;

    int column(float coordinate) { return static_cast<int>(std::floor(coordinate / Terrain::cellSize)); }

    float effectiveMass(const MassProperties& mass, const glm::vec3& arm, const glm::vec3& direction)
    {
        const auto lever = glm::cross(arm, direction);
        const float inverse = mass.inverseMass + glm::dot(lever, mass.inverseInertia * lever);
        return inverse > 0 ? 1.0f / inverse : 0.0f;
    }

    struct Contact
    {
        std::size_t index;
        glm::vec3 point;
        float depth;
    };

    struct Group
    {
        glm::vec3 normalSum{0};
        glm::vec3 pointSum{0};
        std::vector<Contact> contacts;
        // Distinct voxel columns facing the ground, keyed in the contact plane.
        std::map<std::pair<int,int>, float> columns;
        glm::vec3 normal{0};
        glm::vec3 point{0};
        float capacity = 0;
        bool crushing = false;
    };
}

void AircraftCrush::rebuild(const AircraftStructure& structure)
{
    voxels_ = structure.voxels();
    radius_ = 0;
    for (const auto& voxel : voxels_) radius_ = std::max(radius_, glm::length(voxel.restCenter));
    radius_ += cell;
}

float AircraftCrush::ceiling(float x, float z)
{
    const auto key = (static_cast<std::uint64_t>(static_cast<std::uint32_t>(column(x))) << 32) |
                     static_cast<std::uint32_t>(column(z));
    if (const auto found = ceilings_.find(key); found != ceilings_.end()) return found->second;
    if (ceilings_.size() > 8192) ceilings_.clear();
    return ceilings_.emplace(key, terrain_.solidCeiling(x, z)).first->second;
}

std::optional<float> AircraftCrush::groundBelow(const glm::vec3& position, float reach, float drop)
{
    float highest = std::numeric_limits<float>::lowest();
    const int firstX = column(position.x - reach), lastX = column(position.x + reach);
    const int firstZ = column(position.z - reach), lastZ = column(position.z + reach);
    for (int z = firstZ; z <= lastZ; ++z) for (int x = firstX; x <= lastX; ++x)
        highest = std::max(highest, ceiling((x + 0.5f) * Terrain::cellSize, (z + 0.5f) * Terrain::cellSize));
    if (position.y - reach - drop - probe > highest) return std::nullopt;
    return highest;
}

AircraftCrush::Step AircraftCrush::predict(const BodyState& body, const MassProperties& mass, float seconds, bool rigidUnavailable)
{
    Step step;
    step.crushing = rigidUnavailable;
    step.linearVelocity = body.linearVelocity;
    step.angularVelocity = body.angularVelocity;
    if (voxels_.empty() || mass.inverseMass <= 0) { wear_ = 0; return step; }

    const auto& pose = body.transform;
    const glm::vec3 com = pose.position + pose.rotation * body.centerOfMass;
    const float sweep = (glm::length(body.linearVelocity) + glm::length(body.angularVelocity) * radius_) * seconds;
    const auto ground = groundBelow(pose.position, radius_ + sweep, sweep);
    if (!ground) { wear_ = 0; return step; }

    const glm::mat3 rotation = glm::mat3_cast(pose.rotation);
    std::array<Group, 6> groups;
    for (std::size_t i = 0; i < voxels_.size(); ++i)
    {
        const auto& voxel = voxels_[i];
        if (voxel.crushForce <= 0) continue;
        const auto p = pose.position + rotation * voxel.restCenter;
        if (p.y - sweep - probe > *ground) continue;
        const auto velocity = step.linearVelocity + glm::cross(step.angularVelocity, p - com);
        const auto q = p + velocity * seconds;
        const float top = ceiling(q.x, q.z);
        if (q.y - probe >= top) continue;
        const bool inside = q.y < top && terrain_.solidAt(q);
        if (!inside && !terrain_.solidAt(q - glm::vec3{0, probe, 0})) continue;

        // Terrain is made of axis-aligned columns: classify the face being entered.
        glm::vec3 normal{0, 1, 0};
        if (inside && p.y < top - 0.01f)
        {
            const int px = column(p.x), qx = column(q.x), pz = column(p.z), qz = column(q.z);
            if (px != qx && (pz == qz || std::abs(velocity.x) >= std::abs(velocity.z)))
                normal = {qx > px ? -1.0f : 1.0f, 0, 0};
            else if (pz != qz)
                normal = {0, 0, qz > pz ? -1.0f : 1.0f};
            else if (const float speed = glm::length(velocity); speed > 0.5f)
                normal = -velocity / speed; // Crater wall or other carved surface.
        }
        int axis = 0;
        for (int a = 1; a < 3; ++a) if (std::abs(normal[a]) > std::abs(normal[axis])) axis = a;
        auto& group = groups[axis * 2 + (normal[axis] > 0)];
        group.normalSum += normal;
        group.pointSum += q;
        group.contacts.push_back({i, q, -glm::dot(normal, q)});
        const int u = (axis + 1) % 3, v = (axis + 2) % 3;
        auto& strength = group.columns[{static_cast<int>(std::floor(q[u] / cell)), static_cast<int>(std::floor(q[v] / cell))}];
        strength = std::max(strength, voxel.crushForce);
    }

    // Decide with the incoming state whether any patch yields this step.
    for (auto& group : groups)
    {
        if (group.contacts.empty()) continue;
        step.contact = true;
        group.normal = glm::normalize(group.normalSum);
        group.point = group.pointSum / static_cast<float>(group.contacts.size());
        for (const auto& [key, force] : group.columns) group.capacity += force * seconds;
        const auto arm = group.point - com;
        const float closing = -glm::dot(step.linearVelocity + glm::cross(step.angularVelocity, arm), group.normal);
        group.crushing = effectiveMass(mass, arm, group.normal) * std::max(closing, 0.0f) > group.capacity;
        step.crushing |= group.crushing || closing > rigidClosingSpeedLimit;
    }
    if (!step.contact) { wear_ = 0; return step; }

    const auto applyImpulse = [&](const glm::vec3& arm, const glm::vec3& impulse) {
        step.linearVelocity += mass.inverseMass * impulse;
        step.angularVelocity += mass.inverseInertia * glm::cross(arm, impulse);
    };

    if (step.crushing)
    {
        // Rigid contacts are disabled for this step, so every patch is resolved here:
        // yielding patches transmit only their crush load, holding patches stop fully.
        std::ranges::stable_sort(groups, std::greater{}, &Group::crushing);
        for (const auto& group : groups)
        {
            if (group.contacts.empty()) continue;
            const auto arm = group.point - com;
            const auto velocity = step.linearVelocity + glm::cross(step.angularVelocity, arm);
            const float closing = -glm::dot(velocity, group.normal);
            if (closing <= 0) continue;
            const float normalImpulse = std::min(effectiveMass(mass, arm, group.normal) * closing, group.capacity);
            auto impulse = group.normal * normalImpulse;
            const auto tangential = velocity + group.normal * closing;
            if (const float slide = glm::length(tangential); slide > 1e-3f)
            {
                const auto direction = tangential / slide;
                const float mu = group.crushing ? crushFriction : contactFriction;
                impulse -= direction * std::min(mu * normalImpulse, effectiveMass(mass, arm, direction) * slide);
            }
            applyImpulse(arm, impulse);
            if (group.crushing && (!step.impact || closing > step.impact->closingSpeed))
                step.impact = StaticImpact{group.point, group.normal, closing, velocity};
        }
        return step;
    }

    // Holding contacts: the rigid solver supports the aircraft; sliding abrades the skin.
    for (auto& group : groups)
    {
        if (group.contacts.empty()) continue;
        const auto arm = group.point - com;
        const auto velocity = step.linearVelocity + glm::cross(step.angularVelocity, arm);
        const float closing = std::max(0.0f, -glm::dot(velocity, group.normal));
        const float slide = glm::length(velocity - group.normal * glm::dot(velocity, group.normal));
        if (slide < 1.0f) continue;
        const float load = effectiveMass(mass, arm, group.normal) * closing / seconds +
                           std::max(0.0f, group.normal.y) * gravity / mass.inverseMass;
        wear_ += wearFraction * contactFriction * load * slide * seconds;
        std::ranges::sort(group.contacts, std::greater{}, &Contact::depth);
        for (const auto& contact : group.contacts)
        {
            const float energy = voxels_[contact.index].crushForce * cell;
            if (wear_ < energy) break;
            wear_ -= energy;
            step.worn.push_back(contact.index);
        }
    }
    // Do not bank abrasion across long slides with no material left to remove.
    wear_ = std::min(wear_, 4000.0f * cell);
    return step;
}

std::vector<std::size_t> AircraftCrush::crushed(const BodyState& body)
{
    std::vector<std::size_t> result;
    const auto& pose = body.transform;
    const auto ground = groundBelow(pose.position, radius_, 0);
    if (!ground) return result;
    const glm::mat3 rotation = glm::mat3_cast(pose.rotation);
    for (std::size_t i = 0; i < voxels_.size(); ++i)
    {
        if (voxels_[i].crushForce <= 0) continue;
        const auto p = pose.position + rotation * voxels_[i].restCenter;
        if (p.y >= *ground || p.y >= ceiling(p.x, p.z)) continue;
        if (terrain_.solidAt(p)) result.push_back(i);
    }
    return result;
}
