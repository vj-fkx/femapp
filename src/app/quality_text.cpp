#include "quality_text.hpp"

#include <QCoreApplication>

#include <array>
#include <cmath>

namespace fem::app {

namespace {

// The translation context of these texts (REQ-023-21).
class QualityText
{
    Q_DECLARE_TR_FUNCTIONS(fem::app::QualityText)
};

bool isAngle(mesher::QualityMetric metric)
{
    return metric == mesher::QualityMetric::MinAngle || metric == mesher::QualityMetric::MaxAngle;
}

QString number(double value)
{
    if (std::isinf(value)) {
        return value > 0.0 ? QStringLiteral("∞") : QStringLiteral("-∞");
    }
    return QString::number(value, 'g', 3);
}

// "< 0.3" or "> 5", with the degree sign for the angles.
QString limitText(mesher::QualityMetric metric, double limit)
{
    const QString sign = mesher::lowerIsWorse(metric) ? QStringLiteral("< ") : QStringLiteral("> ");
    return sign + qualityValueText(metric, limit);
}

} // namespace

QString qualityMetricName(mesher::QualityMetric metric)
{
    switch (metric) {
    case mesher::QualityMetric::ScaledJacobian:
        return QualityText::tr("Scaled Jacobian");
    case mesher::QualityMetric::AspectRatio:
        return QualityText::tr("Aspect Ratio");
    case mesher::QualityMetric::MinAngle:
        return QualityText::tr("Minimum Angle");
    case mesher::QualityMetric::MaxAngle:
        return QualityText::tr("Maximum Angle");
    }
    return {};
}

QString qualityValueText(mesher::QualityMetric metric, double value)
{
    if (std::isnan(value)) {
        return QStringLiteral("-");
    }
    const QString text = number(value);
    return isAngle(metric) && std::isfinite(value) ? text + QStringLiteral("°") : text;
}

QString qualityLegendTitle(mesher::QualityMetric metric)
{
    const QString name = qualityMetricName(metric);
    return isAngle(metric) ? name + QStringLiteral(" [°]") : name;
}

QStringList qualityReportLines(const core::Mesh& mesh, const mesher::MeshQuality& quality,
                               const mesher::QualityLimits& limits)
{
    constexpr std::array kMetrics = {
        mesher::QualityMetric::ScaledJacobian, mesher::QualityMetric::AspectRatio,
        mesher::QualityMetric::MinAngle, mesher::QualityMetric::MaxAngle};
    QStringList lines;
    const mesher::QualityStats first = mesher::qualityStats(mesh, quality, kMetrics[0], limits);
    if (first.measured == 0) {
        return lines;
    }
    lines.append(QualityText::tr("Mesh quality (%1 area, %2 volume elements):")
                     .arg(first.area)
                     .arg(first.volume));
    if (first.inverted > 0) {
        lines.append(QualityText::tr("Warning: %1 inverted elements; the first is element %2.")
                         .arg(first.inverted)
                         .arg(mesh.elementId(first.firstInverted)));
    }
    for (const mesher::QualityMetric metric : kMetrics) {
        const mesher::QualityStats stats = mesher::qualityStats(mesh, quality, metric, limits);
        // The limit of the area elements, or of the volume ones when there
        // are no area elements (the angles differ).
        const int dimension = stats.area > 0 ? 2 : 3;
        lines.append(QualityText::tr("  %1: worst %2, %3 poor (%4).")
                         .arg(qualityMetricName(metric), qualityValueText(metric, stats.worstValue))
                         .arg(stats.poor)
                         .arg(limitText(metric, mesher::limitOf(limits, metric, dimension))));
    }
    return lines;
}

QString meshStageText(mesher::MeshStage stage, int done, int total)
{
    switch (stage) {
    case mesher::MeshStage::Bars:
        return QualityText::tr("Meshing bars…");
    case mesher::MeshStage::Regions:
        return QualityText::tr("Meshing regions %1 of %2…").arg(done).arg(total);
    case mesher::MeshStage::Solids:
        return QualityText::tr("Meshing solids %1 of %2…").arg(done).arg(total);
    case mesher::MeshStage::Quality:
        return QualityText::tr("Computing quality…");
    case mesher::MeshStage::Scene:
        return QualityText::tr("Building the view…");
    case mesher::MeshStage::Surfaces: // REQ-027-26: faces done of the total
        return QualityText::tr("Meshing surface faces %1 of %2…").arg(done).arg(total);
    case mesher::MeshStage::Elevation: // REQ-028-14
        return QualityText::tr("Adding mid-edge nodes…");
    case mesher::MeshStage::Curving: // REQ-029-01 to 07
        return QualityText::tr("Placing nodes on the geometry…");
    case mesher::MeshStage::Tetrahedra: // REQ-037-13: solids done of the total
        return QualityText::tr("Filling solids with tetrahedra %1 of %2…").arg(done).arg(total);
    }
    return {};
}

QString qualityNoElements()
{
    return QualityText::tr("No area or volume elements");
}

QString qualityPoorSuffix()
{
    return QualityText::tr(" (poor)");
}

} // namespace fem::app
