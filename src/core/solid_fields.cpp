#include <fem/core/element_type.hpp>
#include <fem/core/solid.hpp>
#include <fem/core/solid_element.hpp>
#include <fem/core/solid_fields.hpp>

#include <tbb/blocked_range.h>
#include <tbb/parallel_for.h>
#include <tbb/task_arena.h>

#include <algorithm>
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

// REQ-025-21: a stress or strain quantity of one corner; the derived ones
// from the stress tensor itself (before any averaging).
double tensorValue(const SolidTensor& stress, const SolidTensor& strain,
                   ResultQuantity quantity) noexcept
{
    switch (quantity) {
    case ResultQuantity::Sxx:
        return stress.xx;
    case ResultQuantity::Syy:
        return stress.yy;
    case ResultQuantity::Szz:
        return stress.zz;
    case ResultQuantity::Sxy:
        return stress.xy;
    case ResultQuantity::Syz:
        return stress.yz;
    case ResultQuantity::Szx:
        return stress.zx;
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
    case ResultQuantity::Ezz:
        return strain.zz;
    case ResultQuantity::Gxy:
        return strain.xy;
    case ResultQuantity::Gyz:
        return strain.yz;
    case ResultQuantity::Gzx:
        return strain.zx;
    default:
        return kNoValue;
    }
}

template <typename Body>
void forEach(std::size_t count, int threads, const Body& body)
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

// The value of an element at a corner, NaN where there is none.
double cornerOf(const StaticResult& result, ElementIndex element, int corner,
                ResultQuantity quantity)
{
    const auto e = static_cast<std::size_t>(element);
    if (!result.mesh || element < 0 || e >= result.solids.size()) {
        return kNoValue;
    }
    const SolidResult& solid = result.solids[e];
    if (corner < 0 || corner >= solid.corners) {
        return kNoValue;
    }
    const auto k = static_cast<std::size_t>(corner);
    if (isDisplacement(quantity)) {
        const auto node = static_cast<std::size_t>(result.mesh->elementNodes(element)[k]);
        return node < result.displacements.size()
                   ? displacementOf(result.displacements[node], quantity)
                   : kNoValue;
    }
    if (!isPlaneQuantity(quantity)) {
        return kNoValue; // forces and rotations
    }
    return tensorValue(solid.stress.at(k), solid.strain.at(k), quantity);
}

} // namespace

SolidCorners solidCorners(const StaticResult& result)
{
    SolidCorners corners;
    if (!result.mesh) {
        return corners;
    }
    const Mesh& mesh = *result.mesh;
    corners.offsets.push_back(0U);
    const auto count = static_cast<ElementIndex>(result.solids.size());
    for (ElementIndex e = 0; e < count; ++e) {
        const SolidResult& solid = result.solids[static_cast<std::size_t>(e)];
        if (solid.corners == 0) {
            continue;
        }
        const auto nodes = mesh.elementNodes(e);
        corners.elements.push_back(e);
        for (int k = 0; k < solid.corners; ++k) {
            corners.nodes.push_back(nodes[static_cast<std::size_t>(k)]);
        }
        corners.offsets.push_back(static_cast<std::uint32_t>(corners.nodes.size()));
    }
    return corners;
}

std::optional<double> solidCornerValue(const StaticResult& result, ElementIndex element, int corner,
                                       ResultQuantity quantity)
{
    const auto e = static_cast<std::size_t>(element);
    if (element < 0 || e >= result.solids.size() || corner < 0 ||
        corner >= result.solids[e].corners ||
        (!isDisplacement(quantity) && !isPlaneQuantity(quantity))) {
        return std::nullopt;
    }
    return cornerOf(result, element, corner, quantity);
}

SolidField solidField(const StaticResult& result, const SolidCorners& corners,
                      ResultQuantity quantity, Averaging averaging, int threads)
{
    SolidField field;
    field.quantity = quantity;
    field.averaging = averaging;
    const std::size_t cornerCount = corners.count();
    std::vector<double> raw(cornerCount, kNoValue);
    // Each element writes only its own corners.
    forEach(corners.elements.size(), threads, [&](std::size_t i) {
        const ElementIndex element = corners.elements[i];
        const std::uint32_t first = corners.offsets[i];
        const std::uint32_t last = corners.offsets[i + 1];
        for (std::uint32_t c = first; c < last; ++c) {
            raw[c] = cornerOf(result, element, static_cast<int>(c - first), quantity);
        }
    });

    // REQ-025-21: nodal averages per node and per SolidAssignment, summed in
    // corner order (the same for any number of threads).
    if (averaging == Averaging::Nodal && isPlaneQuantity(quantity) && cornerCount > 0) {
        std::vector<std::int32_t> groupOf(cornerCount, -1);
        for (std::size_t i = 0; i < corners.elements.size(); ++i) {
            const auto e = static_cast<std::size_t>(corners.elements[i]);
            const std::int32_t group = e < result.solidGroup.size() ? result.solidGroup[e] : 0;
            for (std::uint32_t c = corners.offsets[i]; c < corners.offsets[i + 1]; ++c) {
                groupOf[c] = group;
            }
        }
        std::vector<std::uint32_t> order(cornerCount);
        std::iota(order.begin(), order.end(), 0U);
        const auto key = [&](std::uint32_t c) { return std::pair(corners.nodes[c], groupOf[c]); };
        // Stable: within a key, the corners stay in ascending order.
        std::ranges::stable_sort(order,
                                 [&](std::uint32_t a, std::uint32_t b) { return key(a) < key(b); });
        std::vector<std::size_t> runs; // the first position of each key, and the end
        for (std::size_t j = 0; j < cornerCount; ++j) {
            if (j == 0 || key(order[j]) != key(order[j - 1])) {
                runs.push_back(j);
            }
        }
        runs.push_back(cornerCount);
        std::vector<double> averaged(cornerCount, kNoValue);
        forEach(runs.size() - 1, threads, [&](std::size_t r) {
            double sum = 0.0;
            int count = 0;
            for (std::size_t j = runs[r]; j < runs[r + 1]; ++j) {
                if (const double value = raw[order[j]]; std::isfinite(value)) {
                    sum += value;
                    ++count;
                }
            }
            const double mean = count > 0 ? sum / count : kNoValue;
            for (std::size_t j = runs[r]; j < runs[r + 1]; ++j) {
                averaged[order[j]] = mean;
            }
        });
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

} // namespace fem::core
