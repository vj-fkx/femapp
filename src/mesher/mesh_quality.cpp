#include "detail/quality_kernels.hpp"

#include <fem/core/element_type.hpp>
#include <fem/core/shape_functions.hpp>
#include <fem/mesher/mesh_quality.hpp>

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstddef>
#include <limits>
#include <mutex>
#include <span>
#include <thread>
#include <vector>

namespace fem::mesher {

namespace {

using detail::QVec3;

constexpr float kNaN = std::numeric_limits<float>::quiet_NaN();
// Design §5.2: the elements of a block are measured by one thread, which
// then checks for cancellation and reports progress.
constexpr int kBlockSize = 16384;
constexpr int kMaxNodes = 27; // core::kMaxNodes: the order 2 types measured at their nodes

ElementQuality noQuality()
{
    return {.scaledJacobian = kNaN, .aspectRatio = kNaN, .minAngle = kNaN, .maxAngle = kNaN};
}

// The quality of one element of `type` with `nodes` (REQ-023-01 to 04).
ElementQuality qualityOf(const core::Mesh& mesh, core::ElementType type,
                         std::span<const core::NodeIndex> nodes)
{
    const core::ElementTypeInfo& info = core::elementTypeInfo(type);
    if (info.dimension < 2) {
        return noQuality();
    }
    static const QVec3 kUp = QVec3::UnitZ();
    const QVec3* planeNormal = info.dimension == 2 && mesh.liesInXYPlane() ? &kUp : nullptr;

    // REQ-023-02: order 2 types with shape functions also at all their nodes.
    const bool nodal = info.order == 2 && core::hasShapeFunctions(type);
    std::array<QVec3, kMaxNodes> points{};
    const int count = nodal ? info.nodeCount : info.vertexCount;
    for (int k = 0; k < count; ++k) {
        const auto index = static_cast<std::size_t>(k);
        points.at(index) = mesh.nodeCoordinates(nodes[index]);
    }
    const std::span<const QVec3> corners(points.data(), static_cast<std::size_t>(info.vertexCount));
    const detail::CornerQuality q = detail::cornerQuality(info.family, corners, planeNormal);
    double jacobian = q.scaledJacobian;
    if (nodal) {
        jacobian = std::min(
            jacobian,
            detail::nodalScaledJacobian(
                type, std::span<const QVec3>(points.data(), static_cast<std::size_t>(count)),
                planeNormal));
    }
    return {.scaledJacobian = static_cast<float>(jacobian),
            .aspectRatio = static_cast<float>(q.aspectRatio),
            .minAngle = static_cast<float>(q.minAngle),
            .maxAngle = static_cast<float>(q.maxAngle)};
}

struct Chunk
{
    core::ElementType type = core::ElementType::Point1;
    const core::ElementBlock* block = nullptr;
    int from = 0; // local indices in the block
    int to = 0;
};

int threadCount(int threads)
{
    if (threads > 0) {
        return threads;
    }
    return std::max(1, static_cast<int>(std::thread::hardware_concurrency()));
}

} // namespace

float ElementQuality::value(QualityMetric metric) const noexcept
{
    switch (metric) {
    case QualityMetric::ScaledJacobian:
        return scaledJacobian;
    case QualityMetric::AspectRatio:
        return aspectRatio;
    case QualityMetric::MinAngle:
        return minAngle;
    case QualityMetric::MaxAngle:
        return maxAngle;
    }
    return kNaN;
}

bool lowerIsWorse(QualityMetric metric) noexcept
{
    return metric == QualityMetric::ScaledJacobian || metric == QualityMetric::MinAngle;
}

double limitOf(const QualityLimits& limits, QualityMetric metric, int dimension) noexcept
{
    const bool volume = dimension == 3;
    switch (metric) {
    case QualityMetric::ScaledJacobian:
        return limits.scaledJacobian;
    case QualityMetric::AspectRatio:
        return limits.aspectRatio;
    case QualityMetric::MinAngle:
        return volume ? limits.minAngle3d : limits.minAngle2d;
    case QualityMetric::MaxAngle:
        return volume ? limits.maxAngle3d : limits.maxAngle2d;
    }
    return 0.0;
}

void setLimit(QualityLimits& limits, QualityMetric metric, int dimension, double value) noexcept
{
    const bool volume = dimension == 3;
    switch (metric) {
    case QualityMetric::ScaledJacobian:
        limits.scaledJacobian = value;
        break;
    case QualityMetric::AspectRatio:
        limits.aspectRatio = value;
        break;
    case QualityMetric::MinAngle:
        (volume ? limits.minAngle3d : limits.minAngle2d) = value;
        break;
    case QualityMetric::MaxAngle:
        (volume ? limits.maxAngle3d : limits.maxAngle2d) = value;
        break;
    }
}

ElementQuality elementQuality(const core::Mesh& mesh, core::ElementIndex element)
{
    return qualityOf(mesh, mesh.elementType(element), mesh.elementNodes(element));
}

std::optional<MeshQuality> computeQuality(const core::Mesh& mesh, const MeshProgress& progress,
                                          int threads)
{
    MeshQuality quality;
    quality.elements.resize(static_cast<std::size_t>(mesh.elementCount()));

    std::vector<Chunk> chunks;
    for (const core::ElementBlock& block : mesh.blocks()) {
        const int count = block.elementCount();
        for (int from = 0; from < count; from += kBlockSize) {
            chunks.push_back({.type = block.type,
                              .block = &block,
                              .from = from,
                              .to = std::min(count, from + kBlockSize)});
        }
    }

    std::atomic<std::size_t> next{0};
    std::size_t done = 0;
    std::mutex reporting; // keeps the reported fraction growing
    const auto work = [&] {
        for (;;) {
            if (progress.stop.stop_requested()) {
                return;
            }
            const std::size_t k = next.fetch_add(1);
            if (k >= chunks.size()) {
                return;
            }
            const Chunk& chunk = chunks[k];
            const auto nodeCount =
                static_cast<std::size_t>(core::elementTypeInfo(chunk.type).nodeCount);
            const std::span<const core::NodeIndex> connectivity = chunk.block->connectivity;
            for (int local = chunk.from; local < chunk.to; ++local) {
                const auto element = static_cast<std::size_t>(chunk.block->firstElement) +
                                     static_cast<std::size_t>(local);
                quality.elements[element] = qualityOf(
                    mesh, chunk.type,
                    connectivity.subspan(static_cast<std::size_t>(local) * nodeCount, nodeCount));
            }
            const std::scoped_lock lock(reporting);
            ++done;
            if (progress.report) {
                progress.report(static_cast<double>(done) / static_cast<double>(chunks.size()));
            }
        }
    };

    const std::size_t count =
        std::min(static_cast<std::size_t>(threadCount(threads)), chunks.size());
    if (count <= 1) {
        work();
    } else {
        std::vector<std::jthread> workers;
        workers.reserve(count);
        for (std::size_t t = 0; t < count; ++t) {
            workers.emplace_back(work);
        }
    }
    if (progress.stop.stop_requested()) {
        return std::nullopt;
    }
    if (chunks.empty() && progress.report) {
        progress.report(1.0);
    }
    return quality;
}

bool isInverted(const ElementQuality& quality) noexcept
{
    return quality.scaledJacobian <= 0.0F; // false for NaN
}

bool isPoor(const ElementQuality& quality, int dimension, QualityMetric metric,
            const QualityLimits& limits) noexcept
{
    const float value = quality.value(metric);
    if (std::isnan(value) || std::isnan(quality.scaledJacobian)) {
        return false;
    }
    if (isInverted(quality)) {
        return true;
    }
    const double limit = limitOf(limits, metric, dimension);
    return lowerIsWorse(metric) ? value < limit : value > limit;
}

QualityStats qualityStats(const core::Mesh& mesh, const MeshQuality& quality, QualityMetric metric,
                          const QualityLimits& limits)
{
    QualityStats stats;
    const bool lower = lowerIsWorse(metric);
    double sum = 0.0;
    int finite = 0;
    double least = std::numeric_limits<double>::infinity();
    double most = -std::numeric_limits<double>::infinity();
    for (const core::ElementBlock& block : mesh.blocks()) {
        const int dimension = core::elementTypeInfo(block.type).dimension;
        if (dimension < 2) {
            continue;
        }
        const int count = block.elementCount();
        for (int local = 0; local < count; ++local) {
            const core::ElementIndex element = block.firstElement + local;
            const auto index = static_cast<std::size_t>(element);
            if (index >= quality.elements.size()) {
                continue;
            }
            const ElementQuality& q = quality.elements[index];
            ++stats.measured;
            ++(dimension == 2 ? stats.area : stats.volume);
            if (isInverted(q)) {
                ++stats.inverted;
                if (stats.firstInverted < 0) {
                    stats.firstInverted = element;
                }
            }
            if (isPoor(q, dimension, metric, limits)) {
                ++stats.poor;
            }
            const double v = q.value(metric);
            if (std::isnan(v)) {
                continue;
            }
            if (stats.worst < 0 || (lower ? v < stats.worstValue : v > stats.worstValue)) {
                stats.worst = element;
                stats.worstValue = v;
            }
            if (std::isfinite(v)) {
                sum += v;
                ++finite;
                least = std::min(least, v);
                most = std::max(most, v);
            }
        }
    }
    if (finite > 0) {
        stats.min = least;
        stats.max = most;
        stats.mean = sum / static_cast<double>(finite);
    }
    return stats;
}

int binOf(double value, double lower, double upper, int bins) noexcept
{
    if (std::isnan(value)) {
        return -1;
    }
    if (bins < 1 || !(upper > lower)) {
        return 0;
    }
    if (value >= upper) {
        return bins - 1;
    }
    if (value <= lower) {
        return 0;
    }
    const double at = std::floor((value - lower) / (upper - lower) * static_cast<double>(bins));
    return std::clamp(static_cast<int>(at), 0, bins - 1);
}

QualityHistogram qualityHistogram(const MeshQuality& quality, QualityMetric metric, double lower,
                                  double upper, int bins)
{
    QualityHistogram histogram;
    histogram.lower = lower;
    histogram.upper = upper;
    if (bins < 1) {
        return histogram;
    }
    histogram.counts.assign(static_cast<std::size_t>(bins), 0);
    for (const ElementQuality& q : quality.elements) {
        const int bin = binOf(q.value(metric), lower, upper, bins);
        if (bin >= 0) {
            ++histogram.counts[static_cast<std::size_t>(bin)];
        }
    }
    return histogram;
}

} // namespace fem::mesher
