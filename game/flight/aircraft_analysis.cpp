#include "aircraft_analysis.h"

#include <algorithm>
#include <cfloat>
#include <climits>
#include <cmath>
#include <cstdio>
#include <map>
#include <set>
#include <glm/common.hpp>
#include <glm/geometric.hpp>
#include <glm/matrix.hpp>
#include <glm/trigonometric.hpp>
#include <glm/gtc/constants.hpp>

#include "aircraft_blueprint.h"
#include "aircraft_structure.h"

namespace
{
    constexpr float seaLevelDensity = 1.225f;
    constexpr float gravity = 9.81f;

    glm::ivec3 keyOf(glm::vec3 center, float cellSize)
    {
        return glm::ivec3(glm::floor(center / cellSize));
    }

    // Lookup of voxel indices on the lattice around a subset of the design.
    class DenseIndex
    {
    public:
        DenseIndex(std::span<const DesignVoxel> voxels, std::span<const std::size_t> subset, float cellSize)
        {
            low_ = glm::ivec3{INT_MAX};
            glm::ivec3 high{INT_MIN};
            for (const auto i : subset)
            {
                const auto key = keyOf(voxels[i].center, cellSize);
                low_ = glm::min(low_, key);
                high = glm::max(high, key);
            }
            if (subset.empty()) return;
            size_ = high - low_ + 1;
            cells_.assign(static_cast<std::size_t>(size_.x) * size_.y * size_.z, -1);
            for (const auto i : subset) cells_[offset(keyOf(voxels[i].center, cellSize))] = static_cast<int>(i);
        }
        int at(glm::ivec3 key) const
        {
            const auto p = key - low_;
            if (glm::any(glm::lessThan(p, glm::ivec3{0})) || glm::any(glm::greaterThanEqual(p, size_))) return -1;
            return cells_[offset(key)];
        }

    private:
        std::size_t offset(glm::ivec3 key) const
        {
            const auto p = key - low_;
            return (static_cast<std::size_t>(p.z) * size_.y + p.y) * size_.x + p.x;
        }
        glm::ivec3 low_{0}, size_{0};
        std::vector<int> cells_;
    };

    constexpr std::array<glm::ivec3, 6> neighbors{{{1, 0, 0}, {-1, 0, 0}, {0, 1, 0}, {0, -1, 0}, {0, 0, 1}, {0, 0, -1}}};
    // Faces and edges: a diagonal staircase of voxels forms one tilted panel.
    constexpr auto edgeNeighbors = [] {
        std::array<glm::ivec3, 18> result{};
        std::size_t n = 0;
        for (int z = -1; z <= 1; ++z)
            for (int y = -1; y <= 1; ++y)
                for (int x = -1; x <= 1; ++x)
                {
                    const int moved = (x != 0) + (y != 0) + (z != 0);
                    if (moved == 1 || moved == 2) result[n++] = glm::ivec3{x, y, z};
                }
        return result;
    }();

    float helmboldSlope(float aspectRatio)
    {
        return glm::two_pi<float>() * aspectRatio / (2.0f + std::sqrt(aspectRatio * aspectRatio + 4.0f));
    }

    glm::mat3 covariance(std::span<const glm::vec3> points, glm::vec3& mean)
    {
        mean = glm::vec3{0};
        for (const auto p : points) mean += p;
        mean /= static_cast<float>(std::max<std::size_t>(points.size(), 1));
        glm::mat3 result{0};
        for (const auto p : points) result += glm::outerProduct(p - mean, p - mean);
        return result;
    }

    struct Panel
    {
        std::vector<std::size_t> strips; // Indices into the model.
        glm::vec3 centroid{0};
        float area = 0;
        float rootX = 0;
        float rootChord = 0;
        bool horizontal = false;
    };
}

void AircraftAnalysis::symmetricEigen(const glm::mat3& matrix, glm::vec3& values, glm::mat3& vectors)
{
    auto a = matrix;
    glm::mat3 v{1};
    for (int sweep = 0; sweep < 32; ++sweep)
    {
        int p = 0, q = 1;
        float largest = std::abs(a[1][0]);
        if (std::abs(a[2][0]) > largest) { p = 0; q = 2; largest = std::abs(a[2][0]); }
        if (std::abs(a[2][1]) > largest) { p = 1; q = 2; largest = std::abs(a[2][1]); }
        if (largest < 1e-12f) break;
        const float theta = 0.5f * std::atan2(2.0f * a[q][p], a[q][q] - a[p][p]);
        const float c = std::cos(theta), s = std::sin(theta);
        glm::mat3 j{1};
        j[p][p] = c;
        j[q][q] = c;
        j[q][p] = s;
        j[p][q] = -s;
        a = glm::transpose(j) * a * j;
        v = v * j;
    }
    std::array<int, 3> order{0, 1, 2};
    std::ranges::sort(order, [&](int x, int y) { return a[x][x] < a[y][y]; });
    for (int i = 0; i < 3; ++i)
    {
        values[i] = a[order[i]][order[i]];
        vectors[i] = v[order[i]];
    }
}

float AircraftAnalysis::flapEffectiveness(float chordFraction)
{
    if (chordFraction <= 0.0f) return 0.0f;
    if (chordFraction >= 0.95f) return 1.0f;
    const float theta = std::acos(2.0f * chordFraction - 1.0f);
    return 1.0f - (theta - std::sin(theta)) / glm::pi<float>();
}

AircraftAnalysis::MassSummary AircraftAnalysis::massProperties(std::span<const DesignVoxel> voxels, float cellSize)
{
    MassSummary result;
    for (const auto& voxel : voxels)
    {
        const float mass = voxelInfo(voxel.voxel).mass;
        result.mass += mass;
        result.center += voxel.center * mass;
    }
    if (result.mass <= 0) return result;
    result.center /= result.mass;
    for (const auto& voxel : voxels)
    {
        const float mass = voxelInfo(voxel.voxel).mass;
        const auto r = voxel.center - result.center;
        result.inertia += mass * (glm::dot(r, r) * glm::mat3{1} - glm::outerProduct(r, r));
        result.inertia += glm::mat3{mass * cellSize * cellSize / 6.0f};
    }
    return result;
}

void AircraftAnalysis::liftingSurfaces(std::span<const DesignVoxel> voxels, float cellSize, AeroModel& model)
{
    model.strips.clear();
    model.referenceArea = model.liftSlope = model.zeroLift = model.span = model.meanChord = 0;
    std::vector<std::size_t> lifting;
    for (std::size_t i = 0; i < voxels.size(); ++i)
        if (voxelInfo(voxels[i].voxel).lifting) lifting.push_back(i);
    if (lifting.empty()) return;

    const DenseIndex index(voxels, lifting, cellSize);
    // A plate is thin along its normal. Classify each voxel by its shortest run of
    // lifting voxels: X for fins, Y for wings and tails, Z for plates facing the flow.
    std::vector<int> thickness(voxels.size(), -1);
    for (const auto i : lifting)
    {
        const auto key = keyOf(voxels[i].center, cellSize);
        int best = 1, shortest = INT_MAX;
        for (const int axis : {1, 0, 2})
        {
            int run = 1;
            for (const int direction : {1, -1})
                for (int step = 1; step <= 16; ++step)
                {
                    glm::ivec3 next = key;
                    next[axis] += direction * step;
                    if (index.at(next) < 0) break;
                    ++run;
                }
            if (run < shortest)
            {
                shortest = run;
                best = axis;
            }
        }
        thickness[i] = best;
    }

    std::vector<bool> visited(voxels.size());
    std::vector<Panel> panels;
    glm::vec2 horizontalSpan{FLT_MAX, -FLT_MAX};
    for (const auto start : lifting)
    {
        if (visited[start] || thickness[start] == 2) continue;
        const int axis = thickness[start];
        const bool left = voxels[start].center.x < 0;
        std::vector<std::size_t> members{start};
        visited[start] = true;
        for (std::size_t head = 0; head < members.size(); ++head)
        {
            const auto key = keyOf(voxels[members[head]].center, cellSize);
            for (const auto step : edgeNeighbors)
            {
                const int next = index.at(key + step);
                if (next < 0 || visited[next] || thickness[next] != axis) continue;
                // Left and right wing halves are separate panels so each sees its own airflow.
                if (axis == 1 && (voxels[next].center.x < 0) != left) continue;
                visited[next] = true;
                members.push_back(static_cast<std::size_t>(next));
            }
        }

        glm::vec3 normal{0};
        normal[axis] = 1;
        std::vector<glm::vec3> points;
        points.reserve(members.size());
        for (const auto i : members) points.push_back(voxels[i].center);
        if (members.size() >= 12)
        {
            glm::vec3 mean, values;
            glm::mat3 vectors;
            symmetricEigen(covariance(points, mean), values, vectors);
            const auto fitted = vectors[0];
            const float alignment = glm::dot(fitted, normal);
            // Accept tilted planes (dihedral, V-tails) but not a blocky chunk.
            if (std::abs(alignment) > 0.64f && values[0] < 0.5f * values[1]) normal = fitted * (alignment < 0 ? -1.0f : 1.0f);
        }
        auto chord = glm::vec3{0, 0, -1} - normal * glm::dot(glm::vec3{0, 0, -1}, normal);
        if (glm::length(chord) < 0.3f) continue;
        chord = glm::normalize(chord);
        const auto spanAxis = glm::normalize(glm::cross(chord, normal));

        struct Column
        {
            bool controlled = false;
        };
        std::map<std::pair<int, int>, Column> columns;
        int lowT = INT_MAX, highT = INT_MIN, cambered = 0;
        std::vector<int> spanKeys(members.size());
        for (std::size_t m = 0; m < members.size(); ++m)
        {
            const auto& voxel = voxels[members[m]];
            const int t = static_cast<int>(std::floor(glm::dot(voxel.center, spanAxis) / cellSize));
            const int u = static_cast<int>(std::floor(glm::dot(voxel.center, chord) / cellSize));
            spanKeys[m] = t;
            lowT = std::min(lowT, t);
            highT = std::max(highT, t);
            auto& column = columns[{t, u}];
            column.controlled |= voxel.group != 0;
            cambered += voxelBlock(voxel.voxel) == BlockType::wing ? 1 : -1;
            if (axis == 1)
            {
                horizontalSpan.x = std::min(horizontalSpan.x, voxel.center.x - cellSize * 0.5f);
                horizontalSpan.y = std::max(horizontalSpan.y, voxel.center.x + cellSize * 0.5f);
            }
        }
        const float cell2 = cellSize * cellSize;
        const float panelArea = static_cast<float>(columns.size()) * cell2;
        const int spanCells = highT - lowT + 1;
        const float spanLength = static_cast<float>(spanCells) * cellSize;
        // The fuselage or a mirrored half acts as a reflection plane.
        const float aspectRatio = std::clamp(2.0f * spanLength * spanLength / panelArea, 0.5f, 16.0f);
        const float slope = helmboldSlope(aspectRatio);
        const float critical = glm::radians(15.5f + std::clamp((4.0f - aspectRatio) * 2.5f, 0.0f, 10.0f));
        const float induced = 1.0f / (glm::pi<float>() * 0.8f * aspectRatio);
        const float zeroLift = axis == 1 && cambered > 0 ? 0.32f : 0.0f;
        const int stripCount = std::clamp(static_cast<int>(std::ceil(spanLength / 0.8f)), 1, 8);

        struct StripSum
        {
            glm::vec3 center{0};
            int voxels = 0;
            int columns = 0;
            int controlled = 0;
            std::set<int> span;
            std::map<int, int> groups;
        };
        std::vector<StripSum> sums(static_cast<std::size_t>(stripCount));
        // Strips are counted from the root so mirrored panels split identically.
        const bool rootAtHigh = std::abs(highT) < std::abs(lowT);
        const auto stripOf = [&](int t) {
            return static_cast<std::size_t>((rootAtHigh ? highT - t : t - lowT) * stripCount / spanCells);
        };
        for (std::size_t m = 0; m < members.size(); ++m)
        {
            auto& sum = sums[stripOf(spanKeys[m])];
            const auto& voxel = voxels[members[m]];
            sum.center += voxel.center;
            ++sum.voxels;
            sum.span.insert(spanKeys[m]);
            if (voxel.group) ++sum.groups[voxel.group];
        }
        for (const auto& [key, column] : columns)
        {
            auto& sum = sums[stripOf(key.first)];
            ++sum.columns;
            sum.controlled += column.controlled;
        }

        Panel panel;
        panel.horizontal = axis == 1;
        float rootDistance = FLT_MAX;
        int rootT = 0;
        for (const auto i : members)
            if (std::abs(voxels[i].center.x) < rootDistance)
            {
                rootDistance = std::abs(voxels[i].center.x);
                rootT = static_cast<int>(std::floor(glm::dot(voxels[i].center, spanAxis) / cellSize));
            }
        int rootColumns = 0;
        for (const auto& [key, column] : columns) rootColumns += key.first == rootT;
        panel.rootX = rootDistance - cellSize * 0.5f;
        panel.rootChord = static_cast<float>(rootColumns) * cellSize;
        for (const auto& sum : sums)
        {
            if (!sum.voxels) continue;
            AeroStrip strip;
            strip.area = static_cast<float>(sum.columns) * cell2;
            const float width = static_cast<float>(sum.span.size()) * cellSize;
            const float meanChord = strip.area / width;
            strip.center = sum.center / static_cast<float>(sum.voxels) + chord * (meanChord * 0.25f);
            strip.normal = normal;
            strip.chord = chord;
            strip.liftSlope = slope;
            strip.zeroLift = zeroLift;
            strip.criticalAlpha = critical;
            strip.inducedDrag = induced;
            strip.side = axis == 1 ? (strip.center.x < 0 ? 0 : 1) : 2;
            if (!sum.groups.empty())
            {
                const auto dominant = std::ranges::max_element(sum.groups, {}, [](const auto& entry) { return entry.second; });
                strip.control = dominant->first - 1;
                strip.flapEffect = flapEffectiveness(static_cast<float>(sum.controlled) / static_cast<float>(sum.columns));
            }
            panel.strips.push_back(model.strips.size());
            panel.centroid += strip.center * strip.area;
            panel.area += strip.area;
            model.strips.push_back(strip);
        }
        panel.centroid /= std::max(panel.area, 1e-6f);
        panels.push_back(std::move(panel));
    }

    // Lift carries across the fuselage between the wing roots.
    for (auto& panel : panels)
    {
        if (!panel.horizontal || panel.rootX <= cellSize || panel.rootX > 1.2f || panel.strips.empty()) continue;
        auto& root = model.strips[*std::ranges::min_element(panel.strips, {}, [&](std::size_t i) {
            return std::abs(model.strips[i].center.x);
        })];
        const float carried = panel.rootX * panel.rootChord;
        auto carriedCenter = root.center;
        carriedCenter.x = std::copysign(panel.rootX * 0.5f, root.center.x);
        root.center = (root.center * root.area + carriedCenter * carried) / (root.area + carried);
        root.area += carried;
    }

    summarizeLift(model, horizontalSpan.y > horizontalSpan.x ? horizontalSpan.y - horizontalSpan.x : 0.0f);
}

void AircraftAnalysis::summarizeLift(AeroModel& model, float span)
{
    model.referenceArea = model.liftSlope = model.zeroLift = model.meanChord = 0;
    model.span = span;
    // The tail flies in the main wing's downwash, which lowers its effective angle of attack.
    float wingArea = 0, wingZ = 0, wingChord = 0;
    for (const auto& strip : model.strips)
        if (strip.zeroLift > 0)
        {
            wingArea += strip.area;
            wingZ += strip.center.z * strip.area;
        }
    for (auto& strip : model.strips) strip.downwash = 0;
    if (wingArea > 0 && span > 0)
    {
        wingZ /= wingArea;
        wingChord = wingArea / span;
        const float wingAspect = std::max(span * span / wingArea, 1.0f);
        const float gradient = std::clamp(2.0f * helmboldSlope(wingAspect) / (glm::pi<float>() * wingAspect), 0.0f, 0.6f);
        for (auto& strip : model.strips)
            if (strip.zeroLift == 0 && std::abs(strip.normal.y) > 0.5f && strip.center.z > wingZ + 0.6f * wingChord)
                strip.downwash = gradient;
    }

    float slopeSum = 0, zeroSum = 0, criticalSum = 0;
    for (const auto& strip : model.strips)
    {
        const float horizontal = std::abs(strip.normal.y);
        const float area = strip.area * horizontal;
        model.referenceArea += area;
        slopeSum += area * strip.liftSlope;
        zeroSum += area * strip.zeroLift;
        criticalSum += area * strip.criticalAlpha;
    }
    if (model.referenceArea > 0)
    {
        model.liftSlope = slopeSum / model.referenceArea;
        model.zeroLift = zeroSum / model.referenceArea;
        model.criticalAlpha = criticalSum / model.referenceArea;
    }
    if (span > 0) model.meanChord = model.referenceArea / span;
}

void AircraftAnalysis::bodyDrag(std::span<const DesignVoxel> voxels, float cellSize, AeroModel& model)
{
    std::set<std::pair<int, int>> side, plan, front;
    glm::vec3 center{0}, all{0};
    std::size_t body = 0;
    for (const auto& voxel : voxels)
    {
        const auto key = keyOf(voxel.center, cellSize);
        front.insert({key.x, key.y});
        all += voxel.center;
        if (voxelInfo(voxel.voxel).lifting) continue;
        side.insert({key.y, key.z});
        plan.insert({key.x, key.z});
        center += voxel.center;
        ++body;
    }
    const float cell2 = cellSize * cellSize;
    model.bodyDrag = glm::vec3{0.40f * side.size(), 0.40f * plan.size(), 0.08f * front.size()} * cell2;
    if (body) model.bodyCenter = center / static_cast<float>(body);
    else if (!voxels.empty()) model.bodyCenter = all / static_cast<float>(voxels.size());
}

AircraftAnalysis::Hinge AircraftAnalysis::fitHinge(std::span<const DesignVoxel> voxels, std::uint8_t group, float cellSize)
{
    Hinge result;
    std::vector<std::size_t> members, frame;
    for (std::size_t i = 0; i < voxels.size(); ++i)
    {
        if (voxels[i].group == group) members.push_back(i);
        else if (voxels[i].group == 0) frame.push_back(i);
    }
    if (members.empty()) return result;
    const DenseIndex fixed(voxels, frame, cellSize);
    std::vector<glm::vec3> boundary, body;
    for (const auto i : members)
    {
        body.push_back(voxels[i].center);
        const auto key = keyOf(voxels[i].center, cellSize);
        for (const auto step : neighbors)
            if (fixed.at(key + step) >= 0) boundary.push_back(voxels[i].center + glm::vec3{step} * (cellSize * 0.5f));
    }
    glm::vec3 mean, values;
    glm::mat3 vectors;
    symmetricEigen(covariance(body, mean), values, vectors);
    result.axis = vectors[2];
    result.point = mean;
    if (!boundary.empty())
    {
        result.attached = true;
        glm::vec3 boundaryMean, boundaryValues;
        glm::mat3 boundaryVectors;
        symmetricEigen(covariance(boundary, boundaryMean), boundaryValues, boundaryVectors);
        result.point = boundaryMean;
        // A long shared edge is the hinge line; a small root fitting makes an all-moving surface.
        const auto edge = boundaryVectors[2];
        float low = FLT_MAX, high = -FLT_MAX;
        for (const auto p : boundary)
        {
            low = std::min(low, glm::dot(p, edge));
            high = std::max(high, glm::dot(p, edge));
        }
        if (high - low >= cellSize * 2.5f) result.axis = edge;
    }
    // A stable orientation: the dominant component of the axis is positive.
    const auto magnitude = glm::abs(result.axis);
    const int dominant = magnitude.x >= magnitude.y && magnitude.x >= magnitude.z ? 0 : magnitude.y >= magnitude.z ? 1 : 2;
    if (result.axis[dominant] < 0) result.axis = -result.axis;
    result.axis = glm::normalize(result.axis);
    return result;
}

std::vector<DesignVoxel> AircraftAnalysis::designVoxels(const AircraftBlueprint& blueprint)
{
    std::vector<DesignVoxel> result;
    blueprint.forEachVoxel([&](glm::ivec3 cell, std::uint8_t voxel, std::uint8_t group) {
        result.push_back({blueprint.center(cell), voxel, group});
    });
    return result;
}

namespace
{
    struct Sample
    {
        glm::vec3 lift{0};
        glm::vec3 torque{0};
        float liftUp = 0;
    };

    Sample evaluate(const AeroModel& model, float alpha, float speed, glm::vec3 commands = glm::vec3{0})
    {
        std::vector<float> deflections(model.controls.size());
        controlDeflections(model, commands, deflections);
        const glm::vec3 velocity{0, -std::sin(alpha) * speed, -std::cos(alpha) * speed};
        const auto loads = aerodynamicLoads(model, model.centerOfMass, velocity, glm::vec3{0}, seaLevelDensity, deflections);
        const glm::vec3 up{0, std::cos(alpha), -std::sin(alpha)};
        return {loads.lift, loads.torque, glm::dot(loads.force, up)};
    }
}

std::optional<glm::vec3> centerOfPressure(const AeroModel& model, float angleOfAttack)
{
    const auto sample = evaluate(model, angleOfAttack, AircraftReport::referenceSpeed);
    if (std::abs(sample.liftUp) < 1.0f) return std::nullopt;
    return glm::vec3{0, model.centerOfMass.y, model.centerOfMass.z - sample.torque.x / sample.liftUp};
}

AircraftReport analyzeAircraft(const AircraftBlueprint& blueprint)
{
    return analyzeAircraft(blueprint, AircraftStructure(&blueprint));
}

AircraftReport analyzeAircraft(const AircraftBlueprint& blueprint, const AircraftStructure& structure)
{
    AircraftReport report;
    report.voxels = structure.count();
    report.model = structure.aeroModel();
    const auto& model = report.model;
    report.mass = model.mass;
    report.centerOfMass = model.centerOfMass;
    report.inertia = model.inertia;
    report.controls.assign(structure.controls().begin(), structure.controls().end());
    report.propellers.assign(structure.propellers().begin(), structure.propellers().end());
    report.enginePower = structure.enginePower();
    const auto capacity = blueprint.loadoutCapacity();
    report.fuelCapacity = capacity.fuelLiters;
    report.ammoCapacity = capacity.maxRounds(AircraftAmmo::standard);
    auto separated = structure;
    for (const auto& fragment : separated.separate())
    {
        report.looseVoxels += fragment.voxels.count();
        report.looseCenters.push_back(structure.restPoint(fragment.part, fragment.voxels.centroid()));
    }

    char text[128];
    const auto warn = [&](const char* format, auto... values) {
        std::snprintf(text, sizeof(text), format, values...);
        report.warnings.emplace_back(text);
    };
    if (!report.voxels)
    {
        warn("PLACE THE FIRST FRAME VOXEL");
        return report;
    }

    report.wingArea = model.referenceArea;
    report.span = model.span;
    report.meanChord = model.meanChord;
    report.aspectRatio = model.referenceArea > 0 ? model.span * model.span / model.referenceArea : 0;
    report.wingLoading = model.referenceArea > 0 ? report.mass / model.referenceArea : 0;
    const float weight = report.mass * gravity;
    for (const auto& engine : model.engines)
    {
        const float thrust = engineThrust(engine, 0.0f, 1.0f);
        report.staticThrust += thrust;
        report.thrustMoment += glm::cross(engine.mount - report.centerOfMass, engine.direction * thrust);
    }
    report.thrustToWeight = weight > 0 ? report.staticThrust / weight : 0;

    const float speed = AircraftReport::referenceSpeed;
    const float pressure = 0.5f * seaLevelDensity * speed * speed;
    if (model.referenceArea > 0)
    {
        const auto atStall = evaluate(model, model.criticalAlpha * 0.95f, speed);
        if (atStall.liftUp > 1.0f) report.stallSpeed = speed * std::sqrt(weight / atStall.liftUp);
        const auto low = evaluate(model, 0.0f, speed), high = evaluate(model, glm::radians(4.0f), speed);
        const float liftChange = high.liftUp - low.liftUp;
        if (liftChange > 1.0f)
        {
            const float neutralZ = report.centerOfMass.z - (high.torque.x - low.torque.x) / liftChange;
            report.neutralPoint = glm::vec3{0, report.centerOfMass.y, neutralZ};
            if (model.meanChord > 0) report.staticMargin = (neutralZ - report.centerOfMass.z) / model.meanChord;
        }
        // Level flight at 1.3 x stall speed: find the angle of attack and pitch command
        // that give lift equal to weight with no pitching moment.
        if (report.stallSpeed > 0)
        {
            const float trimSpeed = report.stallSpeed * 1.3f;
            float command = 0;
            bool converged = false;
            for (int iteration = 0; iteration < 12; ++iteration)
            {
                float lowAlpha = -0.2f, highAlpha = model.criticalAlpha;
                for (int step = 0; step < 24; ++step)
                {
                    const float mid = 0.5f * (lowAlpha + highAlpha);
                    (evaluate(model, mid, trimSpeed, {command, 0, 0}).liftUp < weight ? lowAlpha : highAlpha) = mid;
                }
                const float alpha = 0.5f * (lowAlpha + highAlpha);
                const float moment = evaluate(model, alpha, trimSpeed, {command, 0, 0}).torque.x;
                const float slope = (evaluate(model, alpha, trimSpeed, {command + 0.05f, 0, 0}).torque.x - moment) / 0.05f;
                if (std::abs(slope) < 1e-3f) break;
                command = std::clamp(command - moment / slope, -1.5f, 1.5f);
                if (std::abs(moment) < 5.0f) { converged = true; break; }
            }
            if (converged) report.trimCommand = command;
        }
    }

    const auto inverseInertia = glm::inverse(model.inertia);
    const auto neutral = evaluate(model, glm::radians(2.0f), speed);
    for (int axis = 0; axis < 3; ++axis)
    {
        // All-moving surfaces stall before full deflection, so take the best command.
        for (const float amount : {0.25f, 0.5f, 0.75f, 1.0f})
        {
            glm::vec3 command{0};
            command[axis] = amount;
            const auto moment = evaluate(model, glm::radians(2.0f), speed, command).torque - neutral.torque;
            const auto acceleration = inverseInertia * moment;
            // Pitch is +X, roll right is -Z and yaw right is -Y.
            const std::array<float, 3> components{acceleration.x, -acceleration.z, -acceleration.y};
            report.authority[axis] = std::max(report.authority[axis], components[static_cast<std::size_t>(axis)]);
        }
    }

    const auto& layout = blueprint.layout();
    if (model.referenceArea <= 0) warn("NO WINGS - PAINT WING OR STABILIZER BLOCKS");
    if (!layout.pilot()) warn("NO PILOT - ADD ONE FROM PARTS");
    const bool engines = layout.moduleCount(ModuleKind::engine) > 0;
    if (!engines && layout.propellers.empty()) warn("NO ENGINE - GLIDER");
    else if (!engines) warn("PROPELLERS WITHOUT AN ENGINE");
    else if (layout.propellers.empty()) warn("ENGINE WITHOUT A PROPELLER");
    if (engines && !layout.propellers.empty() && report.thrustToWeight < 0.2f)
        warn("LOW THRUST TO WEIGHT %.2f", report.thrustToWeight);
    if (engines && !report.fuelCapacity) warn("NO FUEL TANK");
    if (report.looseVoxels) warn("%zu VOXELS NOT CONNECTED", report.looseVoxels);
    if (report.neutralPoint && report.staticMargin < 0.0f) warn("UNSTABLE - CG BEHIND NEUTRAL POINT");
    else if (report.neutralPoint && report.staticMargin > 0.7f) warn("NOSE HEAVY - STATIC MARGIN %.0f%%", report.staticMargin * 100);
    if (model.referenceArea > 0 && (!report.trimCommand || std::abs(*report.trimCommand) > 0.9f))
        warn("CANNOT TRIM FOR LEVEL FLIGHT");
    if (report.stallSpeed * 3.6f > 220.0f) warn("STALL SPEED %.0f KM/H", report.stallSpeed * 3.6f);
    constexpr std::array<const char*, 3> axisNames{"PITCH", "ROLL", "YAW"};
    for (int axis = 0; axis < 3; ++axis)
        if (report.authority[axis] < 0.15f) warn("NO %s CONTROL", axisNames[static_cast<std::size_t>(axis)]);
    for (std::size_t i = 0; i < report.controls.size(); ++i)
    {
        const auto& control = report.controls[i];
        const auto& group = layout.controls[i];
        const char* name = group.name.c_str();
        if (!control.voxels) { warn("%s HAS NO VOXELS", name); continue; }
        if (!control.attached) warn("%s IS NOT ATTACHED", name);
        if (!group.axes[0] && !group.axes[1] && !group.axes[2]) warn("%s HAS NO AXIS", name);
        const float strongest = std::max({std::abs(control.effect.x), std::abs(control.effect.y), std::abs(control.effect.z)});
        for (int axis = 0; axis < 3; ++axis)
            if (group.axes[static_cast<std::size_t>(axis)] && std::abs(control.effect[axis]) < std::max(30.0f, 0.15f * strongest))
                warn("%s HAS LITTLE %s EFFECT", name, axisNames[static_cast<std::size_t>(axis)]);
    }
    if (layout.wheels.empty()) warn("NO WHEELS - AIR START ONLY");
    (void)pressure;
    report.flightReady = report.voxels > 0 && report.looseVoxels == 0 && model.referenceArea > 0;
    return report;
}
