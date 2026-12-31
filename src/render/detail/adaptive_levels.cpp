#include "detail/adaptive_levels.hpp"

#include <fem/core/result_sampling.hpp>

#include <tbb/blocked_range.h>
#include <tbb/parallel_for.h>
#include <tbb/parallel_sort.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <numeric>
#include <utility>

namespace fem::render::detail {

namespace {

using core::ElementType;

int sidesOf(ElementType type) noexcept
{
    return type == ElementType::Tri6 ? 3 : 4;
}

int nodeCountOf(ElementType type) noexcept
{
    return type == ElementType::Tri6 ? 6 : type == ElementType::Quad8 ? 8 : 9;
}

// The relative sag of face `face` at `positions` (float, per node).
double relativeSagAt(const FaceNodes& face, std::span<const Eigen::Vector3f> positions) noexcept
{
    std::array<Eigen::Vector3d, 9> points{};
    const auto count = static_cast<std::size_t>(nodeCountOf(face.type));
    for (std::size_t k = 0; k < count; ++k) {
        const auto node = static_cast<std::size_t>(face.nodes.at(k));
        if (node >= positions.size()) {
            return 0.0;
        }
        points.at(k) = positions[node].cast<double>();
    }
    return relativeSag(face.type, std::span<const Eigen::Vector3d>(points.data(), count));
}

// Per edge (by its middle node) the lowest level of the faces using it.
void edgeLevels(std::span<const FaceNodes> faces, FaceLevels& levels, std::size_t nodeCount)
{
    levels.edge.assign(nodeCount, 0);
    for (std::size_t f = 0; f < faces.size(); ++f) {
        const FaceNodes& face = faces[f];
        const int sides = sidesOf(face.type);
        const std::uint8_t level = levels.face[f];
        for (int s = 0; s < sides; ++s) {
            const auto mid = static_cast<std::size_t>(
                face.nodes.at(static_cast<std::size_t>(sides) + static_cast<std::size_t>(s)));
            if (mid < nodeCount) {
                std::uint8_t& edge = levels.edge[mid];
                edge = edge == 0 ? level : std::min(edge, level);
            }
        }
    }
}

} // namespace

double relativeSag(core::ElementType type, std::span<const Eigen::Vector3d> points) noexcept
{
    const int sides = sidesOf(type);
    if (std::cmp_less(points.size(), nodeCountOf(type))) {
        return 0.0;
    }
    const auto vertex = [&](int k) -> const Eigen::Vector3d& {
        return points[static_cast<std::size_t>(k % sides)];
    };
    // The greatest chord between two vertices.
    double h = 0.0;
    for (int a = 0; a < sides; ++a) {
        for (int b = a + 1; b < sides; ++b) {
            h = std::max(h, (vertex(a) - vertex(b)).norm());
        }
    }
    // The middle of side s at reference point of the side's middle, where the
    // (bi)linear interpolation of the vertices is the mean of its ends; the
    // centre of a Quad9 against the mean of the four vertices.
    double d = 0.0;
    for (int s = 0; s < sides; ++s) {
        const Eigen::Vector3d chord = 0.5 * (vertex(s) + vertex(s + 1));
        d = std::max(
            d,
            (points[static_cast<std::size_t>(sides) + static_cast<std::size_t>(s)] - chord).norm());
    }
    if (type == ElementType::Quad9) {
        const Eigen::Vector3d mean = 0.25 * (vertex(0) + vertex(1) + vertex(2) + vertex(3));
        d = std::max(d, (points[8] - mean).norm());
    }
    if (!(h > 0.0) || !std::isfinite(h) || !std::isfinite(d)) {
        return 0.0;
    }
    return d / h;
}

int sagLevel(double relativeSag) noexcept
{
    if (!(relativeSag > 0.0)) {
        return 1;
    }
    const double n = std::ceil(std::sqrt(relativeSag / kSagTolerance));
    return n >= kMaxFaceLevel ? kMaxFaceLevel : std::max(1, static_cast<int>(n));
}

std::size_t triangleCost(core::ElementType type, int level) noexcept
{
    const auto n = static_cast<std::size_t>(level);
    return (type == ElementType::Tri6 ? 1 : 2) * n * n;
}

FaceLevels adaptiveLevels(std::span<const FaceNodes> faces,
                          std::span<const Eigen::Vector3f> positions,
                          std::span<const Eigen::Vector3f> deformed, std::size_t budget,
                          int minLevel)
{
    minLevel = std::clamp(minLevel, 1, kMaxFaceLevel);
    FaceLevels levels;
    levels.face.resize(faces.size());
    std::vector<float> sags(faces.size());
    tbb::parallel_for(tbb::blocked_range<std::size_t>(0, faces.size(), 4096),
                      [&](const tbb::blocked_range<std::size_t>& range) {
                          for (std::size_t f = range.begin(); f != range.end(); ++f) {
                              double sag = relativeSagAt(faces[f], positions);
                              if (!deformed.empty()) {
                                  sag = std::max(sag, relativeSagAt(faces[f], deformed));
                              }
                              sags[f] = static_cast<float>(sag);
                              levels.face[f] =
                                  static_cast<std::uint8_t>(std::max(minLevel, sagLevel(sag)));
                          }
                      });

    // REQ-029-15: the budget, the flattest faces first.
    std::size_t total = 0;
    for (std::size_t f = 0; f < faces.size(); ++f) {
        total += triangleCost(faces[f].type, levels.face[f]);
    }
    if (total > budget) {
        std::vector<std::uint32_t> order(faces.size());
        std::iota(order.begin(), order.end(), 0U);
        tbb::parallel_sort(order.begin(), order.end(), [&](std::uint32_t a, std::uint32_t b) {
            return sags[a] != sags[b] ? sags[a] < sags[b] : a < b;
        });
        for (const std::uint32_t f : order) {
            if (total <= budget) {
                break;
            }
            const std::size_t now = triangleCost(faces[f].type, levels.face[f]);
            const std::size_t low = triangleCost(faces[f].type, minLevel);
            total -= now - low;
            levels.face[f] = static_cast<std::uint8_t>(minLevel);
        }
    }
    edgeLevels(faces, levels, positions.size());
    return levels;
}

FaceLevels resultLevels(std::span<const FaceNodes> faces, const core::Mesh& mesh,
                        std::span<const Eigen::Vector3d> displacements,
                        const Eigen::Vector3d& origin, int level)
{
    const auto nodeCount = static_cast<std::size_t>(mesh.nodeCount());
    if (level > 0) {
        return fixedLevels(faces, nodeCount, level);
    }
    // The nodes of the faces, their box and their largest displacement.
    std::vector<std::uint8_t> used(nodeCount, 0);
    for (const FaceNodes& face : faces) {
        for (std::size_t k = 0; std::cmp_less(k, nodeCountOf(face.type)); ++k) {
            const auto node = static_cast<std::size_t>(face.nodes.at(k));
            if (node < nodeCount) {
                used[node] = 1;
            }
        }
    }
    std::vector<Eigen::Vector3f> positions(nodeCount, Eigen::Vector3f::Zero());
    Eigen::Vector3d low = Eigen::Vector3d::Constant(std::numeric_limits<double>::infinity());
    Eigen::Vector3d high = -low;
    double largest = 0.0;
    for (std::size_t n = 0; n < nodeCount; ++n) {
        if (used[n] == 0) {
            continue;
        }
        const Eigen::Vector3d p = mesh.nodeCoordinates(static_cast<core::NodeIndex>(n));
        positions[n] = (p - origin).cast<float>();
        low = low.cwiseMin(p);
        high = high.cwiseMax(p);
        if (n < displacements.size() && std::isfinite(displacements[n].norm())) {
            largest = std::max(largest, displacements[n].norm());
        }
    }
    const double side = faces.empty() ? 0.0 : (high - low).maxCoeff();
    std::vector<Eigen::Vector3f> deformed;
    if (largest > 0.0 && side > 0.0) {
        const double scale = core::kAutoScaleFraction * side / largest;
        deformed = positions;
        for (std::size_t n = 0; n < nodeCount && n < displacements.size(); ++n) {
            if (used[n] != 0 && std::isfinite(displacements[n].norm())) {
                deformed[n] += (scale * displacements[n]).cast<float>();
            }
        }
    }
    return adaptiveLevels(faces, positions, deformed, kTriangleBudget, 2);
}

FaceLevels fixedLevels(std::span<const FaceNodes> faces, std::size_t nodeCount, int level)
{
    FaceLevels levels;
    levels.face.assign(faces.size(),
                       static_cast<std::uint8_t>(std::clamp(level, 1, kMaxFaceLevel)));
    edgeLevels(faces, levels, nodeCount);
    return levels;
}

} // namespace fem::render::detail
