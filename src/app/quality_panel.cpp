#include "quality_panel.hpp"

#include "quality_controller.hpp"
#include "quality_histogram.hpp"
#include "quality_text.hpp"

#include <QComboBox>
#include <QDoubleValidator>
#include <QFormLayout>
#include <QHBoxLayout>
#include <QLabel>
#include <QLineEdit>
#include <QLocale>
#include <QPushButton>
#include <QVBoxLayout>

#include <optional>

namespace fem::app {

namespace {

QString limitText(double value)
{
    return QString::number(value, 'g', 6);
}

} // namespace

QualityPanel::QualityPanel(QualityController* controller, QWidget* parent)
    : QWidget(parent)
    , m_controller(controller)
{
    // NOLINTBEGIN(cppcoreguidelines-owning-memory): owned by this widget.
    auto* layout = new QVBoxLayout(this);
    layout->setContentsMargins(4, 4, 4, 4);
    auto* form = new QFormLayout;
    layout->addLayout(form);

    m_metric = new QComboBox(this);
    for (int k = 0; k < mesher::kQualityMetricCount; ++k) {
        const auto metric = static_cast<mesher::QualityMetric>(k);
        m_metric->addItem(qualityMetricName(metric), k);
    }
    form->addRow(tr("Metric:"), m_metric);

    // The decimal separator is the point, as in the commands.
    const auto makeLimit = [this] {
        auto* edit = new QLineEdit(this);
        auto* validator = new QDoubleValidator(edit);
        validator->setLocale(QLocale::c());
        validator->setNotation(QDoubleValidator::StandardNotation);
        edit->setValidator(validator);
        return edit;
    };
    m_limitLabel = new QLabel(tr("Limit:"), this);
    m_limit = makeLimit();
    form->addRow(m_limitLabel, m_limit);
    m_volumeLimitLabel = new QLabel(tr("Volume limit:"), this);
    m_volumeLimit = makeLimit();
    form->addRow(m_volumeLimitLabel, m_volumeLimit);

    m_histogram = new QualityHistogram(this);
    layout->addWidget(m_histogram, 1);

    m_stats = new QLabel(this);
    m_stats->setTextInteractionFlags(Qt::TextSelectableByMouse);
    m_stats->setWordWrap(true);
    layout->addWidget(m_stats);

    auto* buttons = new QHBoxLayout;
    m_selectPoor = new QPushButton(tr("Select Poor"), this);
    m_zoomToWorst = new QPushButton(tr("Zoom to Worst"), this);
    buttons->addWidget(m_selectPoor);
    buttons->addWidget(m_zoomToWorst);
    buttons->addStretch();
    layout->addLayout(buttons);
    // NOLINTEND(cppcoreguidelines-owning-memory)

    connect(m_metric, &QComboBox::activated, this, [this](int index) {
        m_controller->setMetric(
            static_cast<mesher::QualityMetric>(m_metric->itemData(index).toInt()));
    });
    connect(m_limit, &QLineEdit::editingFinished, this, [this] {
        const mesher::QualityStats stats = m_controller->stats();
        editLimit(m_limit, stats.area > 0 || stats.volume == 0 ? 2 : 3);
    });
    connect(m_volumeLimit, &QLineEdit::editingFinished, this,
            [this] { editLimit(m_volumeLimit, 3); });
    connect(m_selectPoor, &QPushButton::clicked, m_controller, &QualityController::selectPoor);
    connect(m_zoomToWorst, &QPushButton::clicked, m_controller, &QualityController::zoomToWorst);
    connect(m_histogram, &QualityHistogram::binClicked, this,
            [this](int bin) { m_controller->selectBin(bin, kBins); });
    connect(m_controller, &QualityController::changed, this, &QualityPanel::refresh);
    refresh();
}

void QualityPanel::editLimit(QLineEdit* edit, int dimension)
{
    bool ok = false;
    const double value = QLocale::c().toDouble(edit->text().trimmed(), &ok);
    const mesher::QualityMetric metric = m_controller->metric();
    // REQ-023-07: an invalid value is refused and the current one comes back.
    if (!ok || !m_controller->setLimit(metric, dimension, value)) {
        edit->setText(limitText(mesher::limitOf(m_controller->limits(), metric, dimension)));
    }
}

void QualityPanel::refresh()
{
    const mesher::QualityMetric metric = m_controller->metric();
    m_metric->setCurrentIndex(m_metric->findData(static_cast<int>(metric)));

    const mesher::QualityStats stats = m_controller->stats();
    const bool any = m_controller->quality() != nullptr && stats.measured > 0;
    const bool angle =
        metric == mesher::QualityMetric::MinAngle || metric == mesher::QualityMetric::MaxAngle;
    const int firstDimension = stats.area > 0 || stats.volume == 0 ? 2 : 3;
    const bool both = angle && stats.area > 0 && stats.volume > 0;
    m_limitLabel->setText(both ? tr("Area limit:") : tr("Limit:"));
    m_limit->setText(limitText(mesher::limitOf(m_controller->limits(), metric, firstDimension)));
    m_volumeLimit->setText(limitText(mesher::limitOf(m_controller->limits(), metric, 3)));
    m_volumeLimitLabel->setVisible(both);
    m_volumeLimit->setVisible(both);

    m_selectPoor->setEnabled(any);
    m_zoomToWorst->setEnabled(any);
    // REQ-023-16
    if (!any) {
        m_histogram->clear();
        m_stats->setText(m_controller->isComputing() ? meshStageText(mesher::MeshStage::Quality)
                                                     : qualityNoElements());
        return;
    }
    const mesher::QualityHistogram histogram = m_controller->histogram(kBins);
    const double limit = m_controller->limit(firstDimension);
    m_histogram->setData(histogram.counts, histogram.lower, histogram.upper, limit,
                         mesher::lowerIsWorse(metric));
    m_stats->setText(tr("Min %1, mean %2, max %3\nPoor: %4, inverted: %5")
                         .arg(qualityValueText(metric, stats.min),
                              qualityValueText(metric, stats.mean),
                              qualityValueText(metric, stats.max))
                         .arg(stats.poor)
                         .arg(stats.inverted));
}

} // namespace fem::app
