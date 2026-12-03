#include "voxel_grid.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <glm/geometric.hpp>

VoxelGrid::VoxelGrid(glm::vec3 origin, glm::ivec3 size, float cellSize)
    : origin_(origin), size_(size), cellSize_(cellSize)
{
    if (cellSize <= 0 || glm::any(glm::lessThan(size, glm::ivec3{0})))
        throw std::invalid_argument("Invalid voxel dimensions");
    cells_.resize(static_cast<std::size_t>(size.x) * size.y * size.z);
}

std::size_t VoxelGrid::index(glm::ivec3 p) const { return (p.z * size_.y + p.y) * size_.x + p.x; }
std::uint8_t VoxelGrid::get(glm::ivec3 p) const
{
    if (glm::any(glm::lessThan(p, glm::ivec3{0})) || glm::any(glm::greaterThanEqual(p, size_))) return 0;
    return cells_[index(p)];
}
void VoxelGrid::set(glm::ivec3 p, std::uint8_t material) { cells_.at(index(p)) = material; }
glm::vec3 VoxelGrid::center(glm::ivec3 p) const { return origin_ + (glm::vec3{p} + 0.5f) * cellSize_; }
std::size_t VoxelGrid::count() const { return std::ranges::count_if(cells_, [](auto c) { return c != 0; }); }
void VoxelGrid::clear() { std::ranges::fill(cells_, 0); }
std::optional<VoxelHit> VoxelGrid::trace(glm::vec3 start, glm::vec3 end) const
{
    const auto delta = end - start;
    float enter = 0, exit = 1;
    glm::vec3 normal{0,1,0};
    const auto maximum = origin_ + glm::vec3{size_} * cellSize_;
    for (int axis = 0; axis < 3; ++axis)
    {
        if (std::abs(delta[axis]) < 1e-8f)
        {
            if (start[axis] < origin_[axis] || start[axis] >= maximum[axis]) return std::nullopt;
            continue;
        }
        float low = (origin_[axis] - start[axis]) / delta[axis];
        float high = (maximum[axis] - start[axis]) / delta[axis];
        if (low > high) std::swap(low, high);
        if (low > enter)
        {
            enter = low;
            normal = glm::vec3{0}; normal[axis] = delta[axis] > 0 ? -1.0f : 1.0f;
        }
        exit = std::min(exit, high);
        if (enter > exit) return std::nullopt;
    }
    // Nudge inside the bounds to choose the entered cell at a negative-facing edge.
    const float from = std::min(exit, enter + 1e-6f);
    auto hit = traceVoxelCells(start + delta * from - origin_, start + delta * exit - origin_, cellSize_,
                              [this](glm::ivec3 cell) { return get(cell) != 0; });
    if (!hit) return std::nullopt;
    if (hit->fraction == 0) { hit->fraction = enter; hit->normal = normal; }
    else hit->fraction = from + hit->fraction * (exit - from);
    return hit;
}
glm::vec3 VoxelGrid::centroid() const
{
    glm::vec3 sum{0};
    std::size_t n = 0;
    for (int z = 0; z < size_.z; ++z) for (int y = 0; y < size_.y; ++y) for (int x = 0; x < size_.x; ++x)
        if (get({x,y,z})) { sum += center({x,y,z}); ++n; }
    return n ? sum / static_cast<float>(n) : origin_;
}

VoxelGrid VoxelGrid::voxelize(const VoxelMesh& mesh, float cellSize, std::span<const glm::vec3> palette)
{
    if (mesh.vertices.empty()) return {};
    glm::vec3 minimum{std::numeric_limits<float>::max()}, maximum{-minimum};
    for (const auto& vertex : mesh.vertices) { minimum = glm::min(minimum, vertex.position); maximum = glm::max(maximum, vertex.position); }
    minimum = glm::floor(minimum / cellSize) * cellSize;
    VoxelGrid grid(minimum, glm::ivec3{glm::ceil((maximum - minimum) / cellSize)}, cellSize);
    struct Crossing { float x; int winding; std::uint8_t material; };
    // Scan along X. Signed crossings preserve the union of overlapping closed solids.
    for (int z = 0; z < grid.size_.z; ++z) for (int y = 0; y < grid.size_.y; ++y)
    {
        auto p = grid.center({0,y,z});
        p.y += cellSize * 0.00013f;
        p.z += cellSize * 0.00017f;
        std::vector<Crossing> hits;
        for (std::size_t i = 0; i + 2 < mesh.indices.size(); i += 3)
        {
            const auto& va = mesh.vertices.at(mesh.indices[i]);
            const auto a = va.position;
            const auto b = mesh.vertices.at(mesh.indices[i+1]).position;
            const auto c = mesh.vertices.at(mesh.indices[i+2]).position;
            const auto ab = b-a, ac = c-a;
            const float determinant = ab.y * ac.z - ab.z * ac.y;
            if (std::abs(determinant) < 1e-8f) continue;
            const float u = ((p.y-a.y) * ac.z - (p.z-a.z) * ac.y) / determinant;
            const float v = (ab.y * (p.z-a.z) - ab.z * (p.y-a.y)) / determinant;
            if (u < 0 || v < 0 || u+v > 1) continue;
            std::uint8_t material = 1;
            float best = std::numeric_limits<float>::max();
            for (std::size_t color = 1; color < palette.size(); ++color)
            {
                const float distance = glm::dot(palette[color]-va.color, palette[color]-va.color);
                if (distance < best) { best = distance; material = static_cast<std::uint8_t>(color); }
            }
            hits.push_back({a.x + u*ab.x + v*ac.x, determinant > 0 ? 1 : -1, material});
        }
        std::ranges::sort(hits, {}, &Crossing::x);
        std::size_t next = 0;
        int winding = 0;
        std::uint8_t material = 1;
        for (int x = 0; x < grid.size_.x; ++x)
        {
            const float px = grid.center({x,y,z}).x;
            while (next < hits.size() && hits[next].x < px)
            {
                winding += hits[next].winding;
                material = hits[next++].material;
            }
            if (winding) grid.set({x,y,z}, material);
        }
    }
    return grid;
}

std::size_t VoxelGrid::cutSphere(glm::vec3 point, float radius)
{
    std::size_t removed = 0;
    for (int z = 0; z < size_.z; ++z) for (int y = 0; y < size_.y; ++y) for (int x = 0; x < size_.x; ++x)
    {
        const glm::ivec3 p{x,y,z};
        const auto d = center(p)-point;
        if (get(p) && glm::dot(d,d) <= radius*radius) { set(p,0); ++removed; }
    }
    return removed;
}

std::vector<VoxelGrid> VoxelGrid::detach(const std::function<bool(glm::vec3)>& attached)
{
    std::vector<VoxelGrid> fragments;
    std::vector<bool> visited(cells_.size());
    constexpr std::array<glm::ivec3,6> steps{{{1,0,0},{-1,0,0},{0,1,0},{0,-1,0},{0,0,1},{0,0,-1}}};
    for (int z = 0; z < size_.z; ++z) for (int y = 0; y < size_.y; ++y) for (int x = 0; x < size_.x; ++x)
    {
        const glm::ivec3 start{x,y,z};
        if (!get(start) || visited[index(start)]) continue;
        std::vector<glm::ivec3> group{start};
        visited[index(start)] = true;
        bool anchored = false;
        glm::ivec3 low = start, high = start;
        for (std::size_t head = 0; head < group.size(); ++head)
        {
            const auto p = group[head];
            anchored |= attached(center(p));
            low = glm::min(low,p); high = glm::max(high,p);
            for (const auto step : steps)
            {
                const auto q = p+step;
                if (get(q) && !visited[index(q)]) { visited[index(q)] = true; group.push_back(q); }
            }
        }
        if (anchored) continue;
        VoxelGrid fragment(origin_ + glm::vec3{low}*cellSize_, high-low+1, cellSize_);
        for (const auto p : group) { fragment.set(p-low,get(p)); set(p,0); }
        fragments.push_back(std::move(fragment));
    }
    return fragments;
}

VoxelMesh VoxelGrid::mesh(std::span<const glm::vec3> palette, glm::vec3 offset,
                          const std::function<bool(glm::vec3)>& solidOutside) const
{
    VoxelMesh result;
    // Greedy rectangles of exposed faces, respecting material boundaries.
    // Direct indexing: this runs for every damaged part on every damaged frame.
    const std::array<int,3> stride{1, size_.x, size_.x * size_.y};
    std::vector<std::uint8_t> mask;
    for (int axis = 0; axis < 3; ++axis) for (int sign : {-1,1})
    {
        const int u = (axis+1)%3, v = (axis+2)%3;
        mask.assign(static_cast<std::size_t>(size_[u])*size_[v], 0);
        for (int slice = 0; slice < size_[axis]; ++slice)
        {
            const bool boundary = sign > 0 ? slice + 1 == size_[axis] : slice == 0;
            for (int j = 0; j < size_[v]; ++j)
            {
                int cell = slice*stride[axis] + j*stride[v];
                for (int i = 0; i < size_[u]; ++i, cell += stride[u])
                {
                    const auto material = cells_[cell];
                    bool covered = false;
                    if (material)
                    {
                        if (!boundary) covered = cells_[cell + sign*stride[axis]] != 0;
                        else if (solidOutside)
                        {
                            glm::ivec3 q{0}; q[axis]=slice+sign; q[u]=i; q[v]=j;
                            covered = solidOutside(center(q));
                        }
                    }
                    mask[j*size_[u]+i] = covered ? 0 : material;
                }
            }
            for (int j = 0; j < size_[v]; ++j) for (int i = 0; i < size_[u];)
            {
                const auto material = mask[j*size_[u]+i];
                if (!material) { ++i; continue; }
                int width=1, height=1;
                while (i+width < size_[u] && mask[j*size_[u]+i+width] == material) ++width;
                bool extend=true;
                while (j+height < size_[v] && extend)
                {
                    for (int k=0; k<width; ++k) if (mask[(j+height)*size_[u]+i+k] != material) { extend=false; break; }
                    if (extend) ++height;
                }
                glm::vec3 p{0}, du{0}, dv{0}, normal{0};
                p[axis]=static_cast<float>(slice+(sign>0)); p[u]=static_cast<float>(i); p[v]=static_cast<float>(j);
                p=origin_+p*cellSize_+offset; du[u]=width*cellSize_; dv[v]=height*cellSize_; normal[axis]=static_cast<float>(sign);
                const auto first=static_cast<unsigned int>(result.vertices.size());
                const auto color=palette[material];
                const std::array corners = sign>0 ? std::array{p,p+du,p+du+dv,p+dv} : std::array{p,p+dv,p+du+dv,p+du};
                for (const auto corner : corners) result.vertices.push_back({corner,normal,color});
                result.indices.insert(result.indices.end(),{first,first+1,first+2,first,first+2,first+3});
                for (int b=0; b<height; ++b) for (int a=0; a<width; ++a) mask[(j+b)*size_[u]+i+a]=0;
                i+=width;
            }
        }
    }
    return result;
}

std::vector<BoxCollider> VoxelGrid::boxes(float density, glm::vec3 offset) const
{
    std::array<float, 256> uniform;
    uniform.fill(density);
    return boxes(uniform, offset);
}

std::vector<BoxCollider> VoxelGrid::boxes(std::span<const float, 256> densities, glm::vec3 offset) const
{
    auto remaining = *this;
    std::vector<BoxCollider> result;
    for (int z=0; z<size_.z; ++z) for (int y=0; y<size_.y; ++y) for (int x=0; x<size_.x; ++x)
    {
        const glm::ivec3 start{x,y,z};
        if (!remaining.get(start)) continue;
        glm::ivec3 extent{1};
        for (int axis=0; axis<3; ++axis)
        {
            while (start[axis]+extent[axis]<size_[axis])
            {
                bool solid=true;
                auto layer=extent; layer[axis]=1;
                for (int k=0; k<layer.z && solid; ++k) for (int j=0; j<layer.y && solid; ++j) for (int i=0; i<layer.x; ++i)
                {
                    auto p=start+glm::ivec3{i,j,k}; p[axis]=start[axis]+extent[axis];
                    if (!remaining.get(p)) { solid=false; break; }
                }
                if (!solid) break;
                ++extent[axis];
            }
        }
        float density=0;
        for (int k=0; k<extent.z; ++k) for (int j=0; j<extent.y; ++j) for (int i=0; i<extent.x; ++i)
        {
            const auto p=start+glm::ivec3{i,j,k};
            density+=densities[remaining.get(p)];
            remaining.set(p,0);
        }
        const auto half=glm::vec3{extent}*(cellSize_*0.5f);
        result.push_back({origin_+glm::vec3{start}*cellSize_+half+offset,half,density/static_cast<float>(extent.x*extent.y*extent.z)});
    }
    return result;
}
