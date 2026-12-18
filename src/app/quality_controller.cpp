#include "quality_controller.hpp"

#include "quality_text.hpp"

#include <fem/core/element_type.hpp>
#include <fem/render/quality_display.hpp>
#include <fem/render/result_display.hpp>
#include <fem/render/selection.hpp>
#include <fem/render/viewport.hpp>

#include <QSettings>
#include <QThread>

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>

namespace fem::app {

namespace {

constexpr int kLegendTicks = 6;

struct LimitKey
{
    mesher::QualityMetric metric;
    int dimension;
    const char* key;
};

// REQ-023-08 (design §5.5): where each limit is kept.
constexpr std::array<LimitKey, 6> kLimitKeys = {{
    {.metric = mesher::QualityMetric::ScaledJacobian,
     .dimension = 2,
     .key = "meshQuality/scaledJacobian"},
    {.metric = mesher::QualityMetric::AspectRatio,
     .dimension = 2,
     .key = "meshQuality/aspectRatio"},
    {.metric = mesher::QualityMetric::MinAngle, .dimension = 2, .key = "meshQuality/minAngle2d"},
    {.metric = mesher::QualityMetric::MaxAngle, .dimension = 2, .key = "meshQuality/maxAngle2d"},
    {.metric = mesher::QualityMetric::MinAngle, .dimension = 3, .key = "meshQuality/minAngle3d"},
    {.metric = mesher::QualityMetric::MaxAngle, .dimension = 3, .key = "meshQuality/maxAngle3d"},
}};
constexpr const char* kMetricKey = "meshQuality/metric";
constexpr const char* kHighlightKey = "meshQuality/highlight";

constexpr std::array<mesher::QualityMetric, mesher::kQualityMetricCount> kMetrics = {
    mesher::QualityMetric::ScaledJacobian, mesher::QualityMetric::AspectRatio,
    mesher::QualityMetric::MinAngle, mesher::QualityMetric::MaxAngle};

} // namespace

QualityController::QualityController(render::Viewport* viewport, QSettings* settings,
                                     QObject* parent)
    : QObject(parent)
    , m_viewport(viewport)
    , m_settings(settings)
{
    readSettings();
}

QualityController::~QualityController()
{
    m_stop.request_stop();
}

bool QualityController::validLimit(mesher::QualityMetric metric, double value) noexcept
{
    if (!std::isfinite(value)) {
        return false;
    }
    switch (metric) {
    case mesher::QualityMetric::ScaledJacobian:
        return value > -1.0 && value <= 1.0;
    case mesher::QualityMetric::AspectRatio:
        return value > 1.0;
    case mesher::QualityMetric::MinAngle:
    case mesher::QualityMetric::MaxAngle:
        return value > 0.0 && value < 180.0;
    }
    return false;
}

void QualityController::readSettings()
{
    if (m_settings == nullptr) {
        return;
    }
    // A value that is missing, not a number or out of its range keeps the
    // default (design §5.5).
    for (const LimitKey& entry : kLimitKeys) {
        const QVariant stored = m_settings->value(QLatin1String(entry.key));
        bool ok = false;
        const double value = stored.toDouble(&ok);
        if (stored.isValid() && ok && validLimit(entry.metric, value)) {
            mesher::setLimit(m_limits, entry.metric, entry.dimension, value);
        }
    }
    bool ok = false;
    const int metric = m_settings->value(QLatin1String(kMetricKey)).toInt(&ok);
    if (ok && metric >= 0 && metric < mesher::kQualityMetricCount) {
        m_metric = static_cast<mesher::QualityMetric>(metric);
    }
    m_highlight = m_settings->value(QLatin1String(kHighlightKey), false).toBool();
}

void QualityController::writeSettings() const
{
    if (m_settings == nullptr) {
        return;
    }
    for (const LimitKey& entry : kLimitKeys) {
        m_settings->setValue(QLatin1String(entry.key),
                             mesher::limitOf(m_limits, entry.metric, entry.dimension));
    }
    m_settings->setValue(QLatin1String(kMetricKey), static_cast<int>(m_metric));
    m_settings->setValue(QLatin1String(kHighlightKey), m_highlight);
}

void QualityController::setMesh(std::shared_ptr<const render::MeshScene> scene,
                                std::shared_ptr<const mesher::MeshQuality> quality, bool report)
{
    // REQ-023-12: an older computation is stopped; its result is dropped by
    // the generation.
    m_stop.request_stop();
    ++m_generation;
    m_scene = std::move(scene);
    m_quality.reset();
    m_computing = false;
    m_report = report;
    if (m_viewport) {
        m_viewport->setQualityDisplay(std::nullopt);
        m_viewport->setQualityLegend(std::nullopt);
    }
    if (!m_scene) {
        emit changed();
        return;
    }
    if (quality) {
        accept(std::move(quality));
        return;
    }
    startComputing();
    emit changed();
}

void QualityController::startComputing()
{
    m_computing = true;
    m_stop = std::stop_source{};

    struct Result
    {
        std::shared_ptr<const core::Mesh> mesh;
        std::stop_token stop;
        std::shared_ptr<const mesher::MeshQuality> quality;
    };
    auto result = std::make_shared<Result>();
    result->mesh = m_scene->sharedMesh();
    result->stop = m_stop.get_token();
    const std::uint64_t generation = m_generation;

    // NOLINTNEXTLINE(bugprone-exception-escape): only allocation failures can escape.
    QThread* thread = QThread::create([result] {
        auto computed = mesher::computeQuality(
            *result->mesh, mesher::MeshProgress{.report = {}, .stop = result->stop, .stage = {}});
        if (computed) {
            result->quality = std::make_shared<const mesher::MeshQuality>(std::move(*computed));
        }
    });
    // Queued: QThread::finished is emitted on the worker thread.
    connect(thread, &QThread::finished, this, [this, result, generation] {
        if (generation != m_generation || !result->quality) {
            return; // REQ-023-12: a stale or cancelled computation
        }
        accept(result->quality);
    });
    connect(thread, &QThread::finished, thread, &QObject::deleteLater);
    thread->start();
}

void QualityController::accept(std::shared_ptr<const mesher::MeshQuality> quality)
{
    m_computing = false;
    if (!m_scene ||
        quality->elements.size() != static_cast<std::size_t>(m_scene->mesh().elementCount())) {
        return;
    }
    m_quality = std::move(quality);
    applyToViewport();
    emit changed();
    if (m_report) {
        m_report = false;
        const QStringList lines = qualityReportLines(m_scene->mesh(), *m_quality, m_limits);
        if (!lines.isEmpty()) {
            emit reportReady(lines);
        }
    }
}

void QualityController::setMetric(mesher::QualityMetric metric)
{
    if (metric == m_metric) {
        return;
    }
    m_metric = metric;
    writeSettings();
    applyToViewport();
    emit changed();
}

bool QualityController::setLimit(mesher::QualityMetric metric, int dimension, double value)
{
    if (!validLimit(metric, value)) {
        return false;
    }
    mesher::setLimit(m_limits, metric, dimension, value);
    writeSettings();
    applyToViewport();
    emit changed();
    return true;
}

void QualityController::setHighlight(bool on)
{
    if (on == m_highlight) {
        return;
    }
    m_highlight = on;
    writeSettings();
    applyToViewport();
    emit changed();
}

void QualityController::setColorByQuality(bool on)
{
    if (!m_viewport) {
        return;
    }
    const render::ColorMode current = m_viewport->displayOptions().color;
    if (on && current != render::ColorMode::ByQuality) {
        m_previousColorMode = current;
        m_viewport->setColorMode(render::ColorMode::ByQuality);
    } else if (!on && current == render::ColorMode::ByQuality) {
        m_viewport->setColorMode(m_previousColorMode.value_or(render::ColorMode::ByDimension));
        m_previousColorMode.reset();
    }
}

int QualityController::elementDimension(core::ElementIndex element) const
{
    return core::elementTypeInfo(m_scene->mesh().elementType(element)).dimension;
}

double QualityController::limit(int dimension) const noexcept
{
    return mesher::limitOf(m_limits, m_metric, dimension);
}

void QualityController::applyToViewport()
{
    if (!m_viewport || !m_scene || !m_quality) {
        return;
    }
    const core::Mesh& mesh = m_scene->mesh();
    const auto count = static_cast<std::size_t>(mesh.elementCount());
    auto values = std::make_shared<std::vector<float>>(count);
    auto marks = std::make_shared<std::vector<render::QualityMark>>(count);
    for (std::size_t e = 0; e < count; ++e) {
        const mesher::ElementQuality& q = m_quality->elements[e];
        (*values)[e] = q.value(m_metric);
        const int dimension = elementDimension(static_cast<core::ElementIndex>(e));
        if (mesher::isInverted(q)) {
            (*marks)[e] = render::QualityMark::Inverted;
        } else if (mesher::isPoor(q, dimension, m_metric, m_limits)) {
            (*marks)[e] = render::QualityMark::Poor;
        }
    }

    // REQ-023-10 (design §5.3): from the worst to the best finite value;
    // widened by 0.5 when they are equal.
    const mesher::QualityStats s = stats();
    const bool lowerWorse = mesher::lowerIsWorse(m_metric);
    double worst = lowerWorse ? s.min : s.max;
    double best = lowerWorse ? s.max : s.min;
    if (s.measured == 0) {
        worst = 0.0;
        best = 1.0;
    } else if (worst == best) {
        worst += lowerWorse ? -0.5 : 0.5;
        best += lowerWorse ? 0.5 : -0.5;
    }
    m_viewport->setQualityDisplay(render::QualityDisplay{
        .values = std::move(values),
        .marks = std::move(marks),
        .worst = worst,
        .best = best,
        .highlight = m_highlight,
    });

    // REQ-023-11: min is the worst value, max the best (the viewport's rule).
    if (s.measured == 0) {
        m_viewport->setQualityLegend(std::nullopt);
        return;
    }
    render::ResultLegend legend;
    legend.title = qualityLegendTitle(m_metric);
    legend.min = worst;
    legend.max = best;
    legend.bands = 0;
    for (int k = 0; k < kLegendTicks; ++k) {
        const double value = worst + (best - worst) * k / (kLegendTicks - 1);
        legend.ticks.emplace_back(value, qualityValueText(m_metric, value));
    }
    const double mark = limit(s.area > 0 ? 2 : 3);
    if (mark >= std::min(worst, best) && mark <= std::max(worst, best)) {
        legend.mark = mark;
    }
    m_viewport->setQualityLegend(std::move(legend));
}

mesher::QualityStats QualityController::stats() const
{
    if (!m_scene || !m_quality) {
        return {};
    }
    return mesher::qualityStats(m_scene->mesh(), *m_quality, m_metric, m_limits);
}

mesher::QualityHistogram QualityController::histogram(int bins) const
{
    if (!m_scene || !m_quality) {
        return {};
    }
    const mesher::QualityStats s = stats();
    return mesher::qualityHistogram(*m_quality, m_metric, s.min, s.max, bins);
}

std::vector<core::ElementIndex> QualityController::poorElements() const
{
    std::vector<core::ElementIndex> poor;
    if (!m_scene || !m_quality) {
        return poor;
    }
    const auto count = static_cast<core::ElementIndex>(m_quality->elements.size());
    for (core::ElementIndex e = 0; e < count; ++e) {
        if (mesher::isPoor(m_quality->elements[static_cast<std::size_t>(e)], elementDimension(e),
                           m_metric, m_limits)) {
            poor.push_back(e);
        }
    }
    return poor;
}

std::vector<core::ElementIndex> QualityController::elementsInBin(int bin, int bins) const
{
    std::vector<core::ElementIndex> in;
    if (!m_scene || !m_quality) {
        return in;
    }
    const mesher::QualityStats s = stats();
    const auto count = static_cast<core::ElementIndex>(m_quality->elements.size());
    for (core::ElementIndex e = 0; e < count; ++e) {
        const double value = m_quality->elements[static_cast<std::size_t>(e)].value(m_metric);
        if (mesher::binOf(value, s.min, s.max, bins) == bin) {
            in.push_back(e);
        }
    }
    return in;
}

namespace {

void selectElements(render::Viewport* viewport, const std::vector<core::ElementIndex>& elements)
{
    if (viewport == nullptr) {
        return;
    }
    render::SelectionItems items;
    items[render::SelectionKind::Element].assign(elements.begin(), elements.end());
    viewport->setSelection(items);
}

} // namespace

void QualityController::selectPoor()
{
    selectElements(m_viewport, poorElements());
}

void QualityController::selectBin(int bin, int bins)
{
    selectElements(m_viewport, elementsInBin(bin, bins));
}

void QualityController::zoomToWorst()
{
    const mesher::QualityStats s = stats();
    if (s.worst < 0 || !m_scene) {
        return;
    }
    selectElements(m_viewport, {s.worst});
    if (!m_viewport) {
        return;
    }
    const core::Mesh& mesh = m_scene->mesh();
    render::Vec3 low = render::Vec3::Constant(std::numeric_limits<double>::infinity());
    render::Vec3 high = -low;
    for (const core::NodeIndex node : mesh.elementNodes(s.worst)) {
        const Eigen::Vector3d p = mesh.nodeCoordinates(node);
        low = low.cwiseMin(p);
        high = high.cwiseMax(p);
    }
    // REQ-023-14 (design §5.4): three times its box around its centre; a
    // point-like box gets a size from its longest side or 1.
    const render::Vec3 centre = 0.5 * (low + high);
    render::Vec3 half = 1.5 * (high - low);
    const double side = std::max(half.maxCoeff(), 0.0);
    half = half.cwiseMax(side > 0.0 ? 0.1 * side : 0.5);
    m_viewport->fitBounds(render::Aabb{.min = centre - half, .max = centre + half});
}

std::optional<QualityController::ElementView>
QualityController::elementView(core::ElementIndex element) const
{
    if (!m_scene || !m_quality || element < 0 ||
        static_cast<std::size_t>(element) >= m_quality->elements.size()) {
        return std::nullopt;
    }
    const mesher::ElementQuality& q = m_quality->elements[static_cast<std::size_t>(element)];
    if (std::isnan(q.scaledJacobian)) {
        return std::nullopt;
    }
    ElementView view{.quality = q, .poor = {}};
    const int dimension = elementDimension(element);
    for (std::size_t k = 0; k < kMetrics.size(); ++k) {
        view.poor.at(k) = mesher::isPoor(q, dimension, kMetrics.at(k), m_limits);
    }
    return view;
}

} // namespace fem::app
