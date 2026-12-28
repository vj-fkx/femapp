#include <fem/core/plane.hpp>
#include <fem/core/plane_element.hpp>
#include <fem/core/plane_fields.hpp>
#include <fem/core/shape_functions.hpp>
#include <fem/core/shell.hpp>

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
#include <span>
#include <utility>
#include <vector>

namespace fem::core {

namespace {

constexpr double kNoValue = std::numeric_limits<double>::quiet_NaN();
// REQ-035-11: cos 20 degrees.
constexpr double kSameSurface = 0.93969262078590838;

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

// REQ-035-09: a force of a shell per length.
double shellForceOf(const ShellTensor& f, ResultQuantity quantity) noexcept
{
    switch (quantity) {
    case ResultQuantity::Nxx:
        return f.nxx;
    case ResultQuantity::Nyy:
        return f.nyy;
    case ResultQuantity::Nxy:
        return f.nxy;
    case ResultQuantity::Mxx:
        return f.mxx;
    case ResultQuantity::Myy:
        return f.myy;
    case ResultQuantity::Mxy:
        return f.mxy;
    case ResultQuantity::Vxz:
        return f.vxz;
    case ResultQuantity::Vyz:
        return f.vyz;
    default:
        return kNoValue;
    }
}

// REQ-035-10: the forces, or the stresses and strains at the side.
double shellValue(const StaticResult& result, ElementIndex element, std::size_t corner,
                  ResultQuantity quantity, ShellSide side) noexcept
{
    const auto e = static_cast<std::size_t>(element);
    const ShellTensor& forces = result.shells.stressOf(element)[corner];
    if (isShellQuantity(quantity)) {
        return shellForceOf(forces, quantity);
    }
    if (quantity == ResultQuantity::Ezz || e >= result.shellThickness.size()) {
        return kNoValue; // the change of thickness is not computed
    }
    const double thickness = result.shellThickness[e];
    return tensorValue(surfaceStress(forces, thickness, side),
                       surfaceStrain(result.shells.strainOf(element)[corner], thickness, side),
                       quantity);
}

// REQ-035-11: the parts of `elements` (the shells of one node and one
// assignment) linked by normals and local x axes within 20 degrees: per
// element, the first one of its part.
void linkShells(const StaticResult& result, std::span<const ElementIndex> elements,
                std::vector<std::size_t>& part)
{
    part.resize(elements.size());
    std::iota(part.begin(), part.end(), std::size_t{0});
    const auto frameOf = [&](std::size_t k) -> const ShellFrame& {
        return result.shellFrames[static_cast<std::size_t>(elements[k])];
    };
    for (std::size_t a = 0; a < elements.size(); ++a) {
        for (std::size_t b = a + 1; b < elements.size(); ++b) {
            const ShellFrame& p = frameOf(a);
            const ShellFrame& q = frameOf(b);
            if (part[a] == part[b] || p.normal.dot(q.normal) < kSameSurface ||
                p.x.dot(q.x) < kSameSurface) {
                continue;
            }
            const std::size_t keep = std::min(part[a], part[b]);
            const std::size_t drop = std::max(part[a], part[b]);
            std::ranges::replace(part, drop, keep);
        }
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
    const auto count = static_cast<ElementIndex>(
        std::max(result.planes.elementCount(), result.shells.elementCount()));
    for (ElementIndex e = 0; e < count; ++e) {
        const std::uint32_t nodeCount = std::max(result.planes.count(e), result.shells.count(e));
        if (nodeCount == 0) {
            continue;
        }
        const auto nodes = mesh.elementNodes(e);
        corners.elements.push_back(e);
        for (std::uint32_t k = 0; k < nodeCount; ++k) {
            corners.nodes.push_back(nodes[static_cast<std::size_t>(k)]);
        }
        corners.offsets.push_back(static_cast<std::uint32_t>(corners.nodes.size()));
    }
    return corners;
}

double cornerValue(const StaticResult& result, ElementIndex element, int corner,
                   ResultQuantity quantity, ShellSide side)
{
    if (!result.mesh || corner < 0) {
        return kNoValue;
    }
    const bool shell = std::cmp_less(corner, result.shells.count(element));
    if (!shell && std::cmp_greater_equal(corner, result.planes.count(element))) {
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
    if (shell) {
        return shellValue(result, element, k, quantity, side);
    }
    return tensorValue(result.planes.stressOf(element)[k], result.planes.strainOf(element)[k],
                       quantity);
}

PlaneField planeField(const StaticResult& result, const PlaneCorners& corners,
                      ResultQuantity quantity, Averaging averaging, int threads, ShellSide side)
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
            raw[c] = cornerValue(result, element, static_cast<int>(c - first), quantity, side);
        }
    });

    // REQ-024-18: nodal averages per node and per PlaneAssignment, summed in
    // corner order (the same for any number of threads).
    if (averaging == Averaging::Nodal && isPlaneQuantity(quantity) && cornerCount > 0) {
        std::vector<std::int32_t> groupOf(cornerCount, -1);
        std::vector<ElementIndex> elementOf(cornerCount, -1);
        for (std::size_t i = 0; i < corners.elements.size(); ++i) {
            const auto e = static_cast<std::size_t>(corners.elements[i]);
            const bool shell = result.shells.count(corners.elements[i]) > 0;
            const auto& groups = shell ? result.shellGroup : result.planeGroup;
            const std::int32_t group = e < groups.size() ? groups[e] : 0;
            for (std::uint32_t c = corners.offsets[i]; c < corners.offsets[i + 1]; ++c) {
                groupOf[c] = group;
                elementOf[c] = corners.elements[i];
            }
        }
        std::vector<std::uint32_t> order(cornerCount);
        std::iota(order.begin(), order.end(), 0U);
        const auto key = [&](std::uint32_t c) { return std::pair(corners.nodes[c], groupOf[c]); };
        std::ranges::stable_sort(order,
                                 [&](std::uint32_t a, std::uint32_t b) { return key(a) < key(b); });
        std::vector<double> averaged(cornerCount, kNoValue);
        std::vector<ElementIndex> around;
        std::vector<std::size_t> part;
        std::size_t begin = 0;
        while (begin < cornerCount) {
            std::size_t end = begin + 1;
            while (end < cornerCount && key(order[end]) == key(order[begin])) {
                ++end;
            }
            // REQ-035-11: the shells of the node, in parts.
            around.clear();
            for (std::size_t j = begin; j < end; ++j) {
                around.push_back(elementOf[order[j]]);
            }
            if (!result.shellFrames.empty() && result.shells.count(around.front()) > 0) {
                linkShells(result, around, part);
            } else {
                part.assign(around.size(), 0);
            }
            for (std::size_t p = 0; p < part.size(); ++p) {
                if (part[p] != p) {
                    continue; // not the first of its part
                }
                double sum = 0.0;
                int count = 0;
                for (std::size_t j = begin; j < end; ++j) {
                    if (const double value = raw[order[j]];
                        part[j - begin] == p && std::isfinite(value)) {
                        sum += value;
                        ++count;
                    }
                }
                const double mean = count > 0 ? sum / count : kNoValue;
                for (std::size_t j = begin; j < end; ++j) {
                    if (part[j - begin] == p) {
                        averaged[order[j]] = mean;
                    }
                }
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

double interpolateNodes(ElementType type, std::span<const double> nodeValues,
                        const Eigen::Vector2d& xi)
{
    // Tri3 and Quad4 by their closed forms (the values of 024, bit for bit).
    if (type == ElementType::Tri3 && nodeValues.size() >= 3) {
        const double u = xi.x();
        const double v = xi.y();
        return (1.0 - u - v) * nodeValues[0] + u * nodeValues[1] + v * nodeValues[2];
    }
    if (type == ElementType::Quad4 && nodeValues.size() >= 4) {
        constexpr std::array<std::array<double, 2>, 4> kCorners = {
            {{-1.0, -1.0}, {1.0, -1.0}, {1.0, 1.0}, {-1.0, 1.0}}};
        double value = 0.0;
        for (std::size_t k = 0; k < 4; ++k) {
            const double n =
                0.25 * (1.0 + xi.x() * kCorners.at(k)[0]) * (1.0 + xi.y() * kCorners.at(k)[1]);
            value += n * nodeValues[k];
        }
        return value;
    }
    // Any other surface type with shape functions, by them.
    if (!hasShapeFunctions(type) || elementTypeInfo(type).dimension != 2) {
        return kNoValue;
    }
    ShapeValues shape;
    evaluateShape(type, {xi.x(), xi.y(), 0.0}, shape);
    if (nodeValues.size() < static_cast<std::size_t>(shape.count)) {
        return kNoValue;
    }
    double value = 0.0;
    for (int k = 0; k < shape.count; ++k) {
        value += shape.n.at(static_cast<std::size_t>(k)) * nodeValues[static_cast<std::size_t>(k)];
    }
    return value;
}

} // namespace fem::core
