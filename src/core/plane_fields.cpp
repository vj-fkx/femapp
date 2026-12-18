#include <fem/core/plane.hpp>
#include <fem/core/plane_element.hpp>
#include <fem/core/plane_fields.hpp>

#include <tbb/blocked_range.h>
#include <tbb/parallel_for.h>
#include <tbb/task_arena.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <numeric>
#include <utility>
#include <vector>

namespace fem::core {

namespace {

constexpr double kNoValue = std::numeric_limits<double>::quiet_NaN();

bool isDisplacement(ResultQuantity quantity) noexcept
{
    return quantity == ResultQuantity::Ux || quantity == ResultQuantity::Uy ||
           quantity == ResultQuantity::Uz || quantity == ResultQuantity::UMagnitude;
}

double displacementOf(const Eigen::Vector3d& u, ResultQuantity quantity) noexcept
{
    switch (quantity) {
    case ResultQuantity::Ux:
        return u.x();
    case ResultQuantity::Uy:
        return u.y();
    case ResultQuantity::Uz:
        return u.z();
    case ResultQuantity::UMagnitude:
        return u.norm();
    default:
        return kNoValue;
    }
}

// REQ-024-17: a stress or strain quantity of one tensor pair; the derived
// ones from the stress tensor itself (before any averaging).
double tensorValue(const PlaneTensor& stress, const PlaneTensor& strain,
                   ResultQuantity quantity) noexcept
{
    switch (quantity) {
    case ResultQuantity::Sxx:
        return stress.xx;
    case ResultQuantity::Syy:
        return stress.yy;
    case ResultQuantity::Sxy:
        return stress.xy;
    case ResultQuantity::Szz:
        return stress.zz;
    case ResultQuantity::S1:
        return principal(stress).s1;
    case ResultQuantity::S2:
        return principal(stress).s2;
    case ResultQuantity::S3:
        return principal(stress).s3;
    case ResultQuantity::VonMises:
        return vonMises(stress);
    case ResultQuantity::Tresca:
        return tresca(stress);
    case ResultQuantity::Exx:
        return strain.xx;
    case ResultQuantity::Eyy:
        return strain.yy;
    case ResultQuantity::Gxy:
        return strain.xy;
    case ResultQuantity::Ezz:
        return strain.zz;
    default:
        return kNoValue;
    }
}

template <typename Body>
void forEachElement(std::size_t count, int threads, const Body& body)
{
    tbb::task_arena arena(threads > 0 ? threads : tbb::task_arena::automatic);
    arena.execute([&] {
        tbb::parallel_for(tbb::blocked_range<std::size_t>(0, count),
                          [&](const tbb::blocked_range<std::size_t>& range) {
                              for (std::size_t i = range.begin(); i != range.end(); ++i) {
                                  body(i);
                              }
                          });
    });
}

} // namespace

PlaneCorners planeCorners(const StaticResult& result)
{
    PlaneCorners corners;
    if (!result.mesh) {
        return corners;
    }
    const Mesh& mesh = *result.mesh;
    corners.offsets.push_back(0U);
    const auto count = static_cast<ElementIndex>(result.planes.size());
    for (ElementIndex e = 0; e < count; ++e) {
        const PlaneResult& plane = result.planes[static_cast<std::size_t>(e)];
        if (plane.corners == 0) {
            continue;
        }
        const auto nodes = mesh.elementNodes(e);
        corners.elements.push_back(e);
        for (int k = 0; k < plane.corners; ++k) {
            corners.nodes.push_back(nodes[static_cast<std::size_t>(k)]);
        }
        corners.offsets.push_back(static_cast<std::uint32_t>(corners.nodes.size()));
    }
    return corners;
}

double cornerValue(const StaticResult& result, ElementIndex element, int corner,
                   ResultQuantity quantity)
{
    const auto e = static_cast<std::size_t>(element);
    if (!result.mesh || element < 0 || e >= result.planes.size()) {
        return kNoValue;
    }
    const PlaneResult& plane = result.planes[e];
    if (corner < 0 || corner >= plane.corners) {
        return kNoValue;
    }
    const auto k = static_cast<std::size_t>(corner);
    if (isDisplacement(quantity)) {
        const NodeIndex node = result.mesh->elementNodes(element)[k];
        const auto n = static_cast<std::size_t>(node);
        return n < result.displacements.size() ? displacementOf(result.displacements[n], quantity)
                                               : kNoValue;
    }
    if (!isPlaneQuantity(quantity)) {
        return kNoValue; // forces and rotations
    }
    return tensorValue(plane.stress.at(k), plane.strain.at(k), quantity);
}

PlaneField planeField(const StaticResult& result, const PlaneCorners& corners,
                      ResultQuantity quantity, Averaging averaging, int threads)
{
    PlaneField field;
    field.quantity = quantity;
    field.averaging = averaging;
    const std::size_t cornerCount = corners.count();
    std::vector<double> raw(cornerCount, kNoValue);
    // Each element writes only its own corners.
    forEachElement(corners.elements.size(), threads, [&](std::size_t i) {
        const ElementIndex element = corners.elements[i];
        const std::uint32_t first = corners.offsets[i];
        const std::uint32_t last = corners.offsets[i + 1];
        for (std::uint32_t c = first; c < last; ++c) {
            raw[c] = cornerValue(result, element, static_cast<int>(c - first), quantity);
        }
    });

    // REQ-024-18: nodal averages per node and per PlaneAssignment, summed in
    // corner order (the same for any number of threads).
    if (averaging == Averaging::Nodal && isPlaneQuantity(quantity) && cornerCount > 0) {
        std::vector<std::int32_t> groupOf(cornerCount, -1);
        for (std::size_t i = 0; i < corners.elements.size(); ++i) {
            const auto e = static_cast<std::size_t>(corners.elements[i]);
            const std::int32_t group = e < result.planeGroup.size() ? result.planeGroup[e] : 0;
            for (std::uint32_t c = corners.offsets[i]; c < corners.offsets[i + 1]; ++c) {
                groupOf[c] = group;
            }
        }
        std::vector<std::uint32_t> order(cornerCount);
        std::iota(order.begin(), order.end(), 0U);
        const auto key = [&](std::uint32_t c) { return std::pair(corners.nodes[c], groupOf[c]); };
        std::ranges::stable_sort(order,
                                 [&](std::uint32_t a, std::uint32_t b) { return key(a) < key(b); });
        std::vector<double> averaged(cornerCount, kNoValue);
        std::size_t begin = 0;
        while (begin < cornerCount) {
            std::size_t end = begin + 1;
            while (end < cornerCount && key(order[end]) == key(order[begin])) {
                ++end;
            }
            double sum = 0.0;
            int count = 0;
            for (std::size_t j = begin; j < end; ++j) {
                if (const double value = raw[order[j]]; std::isfinite(value)) {
                    sum += value;
                    ++count;
                }
            }
            const double mean = count > 0 ? sum / count : kNoValue;
            for (std::size_t j = begin; j < end; ++j) {
                averaged[order[j]] = mean;
            }
            begin = end;
        }
        raw = std::move(averaged);
    }

    field.values.resize(cornerCount);
    bool found = false;
    for (std::size_t c = 0; c < cornerCount; ++c) {
        const double value = raw[c];
        field.values[c] = static_cast<float>(value);
        if (!std::isfinite(value)) {
            continue;
        }
        const auto corner = static_cast<std::uint32_t>(c);
        if (!found || value < field.min.value) {
            field.min = {.value = value, .corner = corner};
        }
        if (!found || value > field.max.value) {
            field.max = {.value = value, .corner = corner};
        }
        found = true;
    }
    return field;
}

double interpolateCorners(ElementType type, std::span<const double> cornerValues,
                          const Eigen::Vector2d& xi)
{
    if (type == ElementType::Tri3 && cornerValues.size() >= 3) {
        const double u = xi.x();
        const double v = xi.y();
        return (1.0 - u - v) * cornerValues[0] + u * cornerValues[1] + v * cornerValues[2];
    }
    if (type == ElementType::Quad4 && cornerValues.size() >= 4) {
        constexpr std::array<std::array<double, 2>, 4> kCorners = {
            {{-1.0, -1.0}, {1.0, -1.0}, {1.0, 1.0}, {-1.0, 1.0}}};
        double value = 0.0;
        for (std::size_t k = 0; k < 4; ++k) {
            const double n =
                0.25 * (1.0 + xi.x() * kCorners.at(k)[0]) * (1.0 + xi.y() * kCorners.at(k)[1]);
            value += n * cornerValues[k];
        }
        return value;
    }
    return kNoValue;
}

} // namespace fem::core
