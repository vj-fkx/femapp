// Feature 023, T06 (design §5.6, §5.7; REQ-023-17, 19, 21): the words of the
// mesh quality: the report of the MESH and of an import, the metric names
// and the stages of the MESH.

#include "quality_text.hpp"

#include <fem/core/mesh_builder.hpp>
#include <fem/mesher/mesh_quality.hpp>

#include <catch2/catch_test_macros.hpp>

#include <array>
#include <cmath>
#include <limits>
#include <utility>

namespace {

namespace core = fem::core;
namespace mesher = fem::mesher;
using fem::app::meshStageText;
using fem::app::qualityLegendTitle;
using fem::app::qualityMetricName;
using fem::app::qualityReportLines;
using fem::app::qualityValueText;
using mesher::QualityMetric;

constexpr float kNaN = std::numeric_limits<float>::quiet_NaN();
constexpr float kInf = std::numeric_limits<float>::infinity();

// Two Tri3 (ids 10 and 11) and a Line2 (id 20).
core::Mesh twoTrianglesAndABar()
{
    core::MeshBuilder builder;
    const std::array<Eigen::Vector3d, 4> points = {
        Eigen::Vector3d(0, 0, 0), Eigen::Vector3d(1, 0, 0), Eigen::Vector3d(1, 1, 0),
        Eigen::Vector3d(0, 1, 0)};
    for (std::size_t i = 0; i < points.size(); ++i) {
        REQUIRE(builder.addNode(static_cast<core::ExternalId>(i + 1), points.at(i)));
    }
    const std::array<core::ExternalId, 3> a = {1, 2, 3};
    const std::array<core::ExternalId, 3> b = {1, 3, 4};
    const std::array<core::ExternalId, 2> bar = {1, 2};
    REQUIRE(builder.addElement(core::ElementType::Tri3, 10, a));
    REQUIRE(builder.addElement(core::ElementType::Tri3, 11, b));
    REQUIRE(builder.addElement(core::ElementType::Line2, 20, bar));
    auto mesh = builder.build();
    REQUIRE(mesh);
    return std::move(*mesh);
}

// Quality by element id: 10 good, 11 as given, the bar without quality.
mesher::MeshQuality qualityOf(const core::Mesh& mesh, const mesher::ElementQuality& second)
{
    mesher::MeshQuality quality;
    quality.elements.resize(static_cast<std::size_t>(mesh.elementCount()));
    for (core::ElementIndex e = 0; e < mesh.elementCount(); ++e) {
        mesher::ElementQuality& q = quality.elements.at(static_cast<std::size_t>(e));
        switch (mesh.elementId(e)) {
        case 10:
            q = {.scaledJacobian = 0.9F, .aspectRatio = 1.2F, .minAngle = 50.0F, .maxAngle = 70.0F};
            break;
        case 11:
            q = second;
            break;
        default:
            q = {.scaledJacobian = kNaN, .aspectRatio = kNaN, .minAngle = kNaN, .maxAngle = kNaN};
        }
    }
    return quality;
}

} // namespace

TEST_CASE("the quality report gives the worst value and the poor count of each metric",
          "[app][quality]")
{
    const core::Mesh mesh = twoTrianglesAndABar();
    const mesher::MeshQuality quality = qualityOf(
        mesh, {.scaledJacobian = 0.2F, .aspectRatio = 6.0F, .minAngle = 15.0F, .maxAngle = 155.0F});
    const QStringList lines = qualityReportLines(mesh, quality, mesher::QualityLimits{});
    REQUIRE(lines.size() == 5);
    CHECK(lines.at(0) == QStringLiteral("Mesh quality (2 area, 0 volume elements):"));
    CHECK(lines.at(1) == QStringLiteral("  Scaled Jacobian: worst 0.2, 1 poor (< 0.3)."));
    CHECK(lines.at(2) == QStringLiteral("  Aspect Ratio: worst 6, 1 poor (> 5)."));
    CHECK(lines.at(3) == QStringLiteral("  Minimum Angle: worst 15°, 1 poor (< 20°)."));
    CHECK(lines.at(4) == QStringLiteral("  Maximum Angle: worst 155°, 1 poor (> 150°)."));
}

TEST_CASE("the quality report warns about inverted elements with the first one", "[app][quality]")
{
    const core::Mesh mesh = twoTrianglesAndABar();
    const mesher::MeshQuality quality = qualityOf(
        mesh,
        {.scaledJacobian = -0.5F, .aspectRatio = kInf, .minAngle = 10.0F, .maxAngle = 160.0F});
    const QStringList lines = qualityReportLines(mesh, quality, mesher::QualityLimits{});
    REQUIRE(lines.size() == 6);
    CHECK(lines.at(1) == QStringLiteral("Warning: 1 inverted elements; the first is element 11."));
    CHECK(lines.at(2) == QStringLiteral("  Scaled Jacobian: worst -0.5, 1 poor (< 0.3)."));
    CHECK(lines.at(3) == QStringLiteral("  Aspect Ratio: worst ∞, 1 poor (> 5)."));
}

TEST_CASE("the quality report is empty without area or volume elements", "[app][quality]")
{
    core::MeshBuilder builder;
    REQUIRE(builder.addNode(1, Eigen::Vector3d(0, 0, 0)));
    REQUIRE(builder.addNode(2, Eigen::Vector3d(1, 0, 0)));
    const std::array<core::ExternalId, 2> bar = {1, 2};
    REQUIRE(builder.addElement(core::ElementType::Line2, 1, bar));
    auto mesh = builder.build();
    REQUIRE(mesh);
    mesher::MeshQuality quality;
    quality.elements.push_back(
        {.scaledJacobian = kNaN, .aspectRatio = kNaN, .minAngle = kNaN, .maxAngle = kNaN});
    CHECK(qualityReportLines(*mesh, quality, mesher::QualityLimits{}).isEmpty());
}

TEST_CASE("the quality metric names, values and stages", "[app][quality]")
{
    CHECK(qualityMetricName(QualityMetric::ScaledJacobian) == QStringLiteral("Scaled Jacobian"));
    CHECK(qualityMetricName(QualityMetric::AspectRatio) == QStringLiteral("Aspect Ratio"));
    CHECK(qualityMetricName(QualityMetric::MinAngle) == QStringLiteral("Minimum Angle"));
    CHECK(qualityMetricName(QualityMetric::MaxAngle) == QStringLiteral("Maximum Angle"));
    CHECK(qualityLegendTitle(QualityMetric::MinAngle) == QStringLiteral("Minimum Angle [°]"));
    CHECK(qualityLegendTitle(QualityMetric::AspectRatio) == QStringLiteral("Aspect Ratio"));
    CHECK(qualityValueText(QualityMetric::MaxAngle, 128.04) == QStringLiteral("128°"));
    CHECK(qualityValueText(QualityMetric::AspectRatio, std::numeric_limits<double>::infinity()) ==
          QStringLiteral("∞"));
    CHECK(qualityValueText(QualityMetric::ScaledJacobian, std::nan("")) == QStringLiteral("-"));
    CHECK(meshStageText(mesher::MeshStage::Bars) == QStringLiteral("Meshing bars…"));
    CHECK(meshStageText(mesher::MeshStage::Regions, 3, 12) ==
          QStringLiteral("Meshing regions 3 of 12…"));
    CHECK(meshStageText(mesher::MeshStage::Quality) == QStringLiteral("Computing quality…"));
    CHECK(meshStageText(mesher::MeshStage::Scene) == QStringLiteral("Building the view…"));
}
