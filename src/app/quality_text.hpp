#pragma once

// Feature 023 (design §5.6, §5.7; REQ-023-17, 19, 21): the words of the mesh
// quality, apart from the widgets so that they can be tested without them.

#include <fem/core/mesh.hpp>
#include <fem/mesher/mesh_progress.hpp>
#include <fem/mesher/mesh_quality.hpp>

#include <QString>
#include <QStringList>

namespace fem::app {

// "Scaled Jacobian", "Aspect Ratio", "Minimum Angle", "Maximum Angle".
[[nodiscard]] QString qualityMetricName(mesher::QualityMetric metric);

// A value of `metric` as shown: 3 significant digits, degrees with "°",
// +inf as "∞".
[[nodiscard]] QString qualityValueText(mesher::QualityMetric metric, double value);

// REQ-023-11: the title of the legend, the name of the metric (with "[°]"
// for the angles).
[[nodiscard]] QString qualityLegendTitle(mesher::QualityMetric metric);

// REQ-023-17 (design §5.7): the quality lines of the MESH and import
// reports: a header with the counts, the inverted warning if any, one line
// per metric. None without area or volume elements.
[[nodiscard]] QStringList qualityReportLines(const core::Mesh& mesh,
                                             const mesher::MeshQuality& quality,
                                             const mesher::QualityLimits& limits);

// REQ-023-19: the stage on the status bar; `done` of `total` regions.
[[nodiscard]] QString meshStageText(mesher::MeshStage stage, int done = 0, int total = 0);

// REQ-023-16: the panel without area or volume elements.
[[nodiscard]] QString qualityNoElements();

// REQ-023-15: " (poor)" after a value past its limit.
[[nodiscard]] QString qualityPoorSuffix();

} // namespace fem::app
