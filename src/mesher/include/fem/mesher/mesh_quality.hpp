#pragma once

// Feature 023 (design §4, §5.1, §5.2; ADR 0022): the quality of the elements
// of a mesh: scaled Jacobian, aspect ratio and the least and greatest angle,
// normalized so that the ideal element of each family scores 1 (Jacobian
// and aspect ratio) or its ideal angles. Definitions follow those of the
// Verdict library, written here.
//
// Area elements in the XY plane are oriented by +Z (an inverted one has a
// negative scaled Jacobian), as elementMeasure; elsewhere by their own mean
// normal, which only catches a fold inside the element.

#include <fem/core/mesh.hpp>
#include <fem/mesher/mesh_progress.hpp>

#include <cstdint>
#include <optional>
#include <vector>

namespace fem::mesher {

enum class QualityMetric : std::uint8_t { ScaledJacobian, AspectRatio, MinAngle, MaxAngle };

inline constexpr int kQualityMetricCount = 4;

// REQ-023-01: 16 bytes (NFR-023-03). NaN in all four for point and line
// elements. Angles in degrees (dihedral for volume elements); the aspect
// ratio is +inf for a degenerate element.
struct ElementQuality
{
    float scaledJacobian = 0.0F;
    float aspectRatio = 0.0F;
    float minAngle = 0.0F;
    float maxAngle = 0.0F;

    [[nodiscard]] float value(QualityMetric metric) const noexcept;
};
static_assert(sizeof(ElementQuality) == 16);

struct MeshQuality
{
    std::vector<ElementQuality> elements; // one per element of the mesh
};

// REQ-023-07: an element is poor in a metric past its limit. The defaults.
struct QualityLimits
{
    double scaledJacobian = 0.3; // poor below
    double aspectRatio = 5.0;    // poor above
    double minAngle2d = 20.0;    // poor below
    double maxAngle2d = 150.0;   // poor above
    double minAngle3d = 10.0;    // dihedral, poor below
    double maxAngle3d = 165.0;   // dihedral, poor above
};

// Lower values are worse for ScaledJacobian and MinAngle.
[[nodiscard]] bool lowerIsWorse(QualityMetric metric) noexcept;

// The limit of `metric` for an element of `dimension` (2 or 3; the angles
// differ, the others not).
[[nodiscard]] double limitOf(const QualityLimits& limits, QualityMetric metric,
                             int dimension) noexcept;
void setLimit(QualityLimits& limits, QualityMetric metric, int dimension, double value) noexcept;

// REQ-023-01 to 05: the quality of every element, on `threads` threads (0:
// all cores); the result does not depend on the count. progress.report goes
// from 0 to 1. Nothing when progress.stop is requested.
[[nodiscard]] std::optional<MeshQuality>
computeQuality(const core::Mesh& mesh, const MeshProgress& progress = {}, int threads = 0);

// The quality of one element (NaN for points and lines).
[[nodiscard]] ElementQuality elementQuality(const core::Mesh& mesh, core::ElementIndex element);

// Scaled Jacobian <= 0. False without quality (NaN).
[[nodiscard]] bool isInverted(const ElementQuality& quality) noexcept;

// REQ-023-07: past the limit of `metric` for an element of `dimension`, or
// inverted. False without quality.
[[nodiscard]] bool isPoor(const ElementQuality& quality, int dimension, QualityMetric metric,
                          const QualityLimits& limits) noexcept;

struct QualityStats
{
    int measured = 0;              // area and volume elements
    int area = 0;                  // of them, area elements
    int volume = 0;                // and volume elements
    double min = 0.0;              // over the finite values
    double mean = 0.0;             // of the finite values
    double max = 0.0;              // finite values only
    core::ElementIndex worst = -1; // by lowerIsWorse; the first on ties
    double worstValue = 0.0;       // may be +inf
    int poor = 0;                  // isPoor
    int inverted = 0;              // isInverted
    core::ElementIndex firstInverted = -1;
};

// REQ-023-13, 17: one pass over the elements.
[[nodiscard]] QualityStats qualityStats(const core::Mesh& mesh, const MeshQuality& quality,
                                        QualityMetric metric, const QualityLimits& limits);

struct QualityHistogram
{
    double lower = 0.0;
    double upper = 1.0;
    std::vector<int> counts; // equal bins of [lower, upper]
};

// REQ-023-13: the bin of a value among `bins` equal bins of [lower, upper]:
// floor((value - lower) / (upper - lower) * bins), clamped to [0, bins - 1];
// +inf and values above go to the last, values below to the first. 0 when
// upper <= lower or bins < 1. -1 for NaN.
[[nodiscard]] int binOf(double value, double lower, double upper, int bins) noexcept;

// The counts of the values of `metric` (NaN left out) in `bins` bins.
[[nodiscard]] QualityHistogram qualityHistogram(const MeshQuality& quality, QualityMetric metric,
                                                double lower, double upper, int bins);

} // namespace fem::mesher
