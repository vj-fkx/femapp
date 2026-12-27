#include "time_history_panel.hpp"

#include "model_controller.hpp"
#include "result_display_settings.hpp"
#include "time_plot.hpp"
#include "transient_ranges.hpp"

#include <QComboBox>
#include <QFileDialog>
#include <QHBoxLayout>
#include <QLabel>
#include <QLineEdit>
#include <QMessageBox>
#include <QPushButton>
#include <QSignalBlocker>
#include <QVBoxLayout>

#include <algorithm>
#include <cstddef>
#include <variant>
#include <vector>

namespace fem::app {

TimeHistoryPanel::TimeHistoryPanel(ModelController* controller, QWidget* parent)
    : QWidget(parent)
    , m_controller(controller)
{
    // NOLINTBEGIN(cppcoreguidelines-owning-memory): owned by this widget.
    auto* outer = new QVBoxLayout(this);
    m_empty = new QLabel(tr("The time history needs the result of a transient analysis."), this);
    m_page = new QWidget(this);
    auto* rows = new QVBoxLayout(m_page);
    auto* choices = new QHBoxLayout;
    auto* nodeLabel = new QLabel(tr("&Node"), m_page);
    m_nodeEdit = new QLineEdit(m_page);
    m_quantity = new QComboBox(m_page);
    m_component = new QComboBox(m_page);
    m_export = new QPushButton(tr("&Export CSV..."), m_page);
    m_readout = new QLabel(m_page);
    m_note = new QLabel(m_page);
    m_plot = new TimePlot(m_page);
    // NOLINTEND(cppcoreguidelines-owning-memory)
    outer->setContentsMargins(4, 4, 4, 4);
    outer->addWidget(m_empty);
    outer->addWidget(m_page, 1);
    rows->setContentsMargins(0, 0, 0, 0);
    m_empty->setWordWrap(true);
    m_note->setWordWrap(true);
    m_nodeEdit->setObjectName(QStringLiteral("historyNode"));
    m_quantity->setObjectName(QStringLiteral("historyQuantity"));
    m_component->setObjectName(QStringLiteral("historyComponent"));
    m_export->setObjectName(QStringLiteral("historyExport"));
    m_readout->setObjectName(QStringLiteral("historyReadout"));
    m_note->setObjectName(QStringLiteral("historyNote"));
    m_empty->setObjectName(QStringLiteral("historyEmpty"));
    nodeLabel->setBuddy(m_nodeEdit);
    m_nodeEdit->setMaximumWidth(m_nodeEdit->fontMetrics().horizontalAdvance(QLatin1Char('0')) * 12);
    m_nodeEdit->setToolTip(
        tr("The number of the node; a node selected in the viewport or in the tables is taken "
           "too"));
    m_readout->setTextInteractionFlags(Qt::TextSelectableByMouse);
    for (int q = 0; q < kHistoryQuantityCount; ++q) {
        m_quantity->addItem(historyName(static_cast<HistoryQuantity>(q)), q);
    }
    for (int c = 0; c < kHistoryComponentCount; ++c) {
        m_component->addItem(componentName(static_cast<HistoryComponent>(c)), c);
    }
    choices->addWidget(nodeLabel);
    choices->addWidget(m_nodeEdit);
    choices->addWidget(m_quantity);
    choices->addWidget(m_component);
    choices->addWidget(m_readout, 1);
    choices->addWidget(m_export);
    rows->addLayout(choices);
    rows->addWidget(m_note);
    rows->addWidget(m_plot, 1);

    connect(m_nodeEdit, &QLineEdit::editingFinished, this, &TimeHistoryPanel::nodeEdited);
    connect(m_quantity, &QComboBox::currentIndexChanged, this, &TimeHistoryPanel::showHistory);
    connect(m_component, &QComboBox::currentIndexChanged, this, &TimeHistoryPanel::showHistory);
    connect(m_export, &QPushButton::clicked, this, &TimeHistoryPanel::exportCsv);
    connect(m_plot, &TimePlot::instantClicked, this, &TimeHistoryPanel::instantChosen);
    connect(controller, &ModelController::resultsChanged, this, &TimeHistoryPanel::refresh);
    connect(controller, &ModelController::documentChanged, this, &TimeHistoryPanel::refresh);
    showHistory();
}

HistoryQuantity TimeHistoryPanel::quantity() const
{
    return static_cast<HistoryQuantity>(m_quantity->currentData().toInt());
}

HistoryComponent TimeHistoryPanel::component() const
{
    return static_cast<HistoryComponent>(m_component->currentData().toInt());
}

void TimeHistoryPanel::showResult(setup::ItemId item, int instant)
{
    m_item = item;
    m_instant = instant;
    refresh();
    m_plot->setCursorAt(instant);
    showReadout();
}

void TimeHistoryPanel::refresh()
{
    // Not kept alive here: a result may take gigabytes.
    const std::shared_ptr<const setup::AnalysisResult> result =
        m_item ? m_controller->results().share(*m_item) : nullptr;
    const setup::UnitSystem units = m_controller->document().units();
    if (result == m_result.lock() && result && units == m_units) {
        return;
    }
    m_result = result;
    m_units = units;
    const auto* transient = result ? std::get_if<core::TransientResult>(&result->data) : nullptr;
    if (transient != nullptr && result->mesh && (!m_node || !result->mesh->findNode(*m_node))) {
        // REQ-034-10: the node that moves the most, in its direction.
        const core::NodeIndex node = std::max<core::NodeIndex>(transient->peak.node, 0);
        if (node < result->mesh->nodeCount()) {
            m_node = result->mesh->nodeId(node);
            const QSignalBlocker block(m_component);
            m_component->setCurrentIndex(std::clamp(transient->peak.direction, 0, 2));
        }
    }
    showHistory();
}

void TimeHistoryPanel::setNode(core::ExternalId node)
{
    if (m_node != node) {
        m_node = node;
        showHistory();
    }
}

void TimeHistoryPanel::nodeEdited()
{
    bool valid = false;
    const qlonglong number = m_nodeEdit->text().trimmed().toLongLong(&valid);
    if (valid) {
        setNode(number);
    } else if (m_node) {
        m_nodeEdit->setText(QString::number(*m_node)); // as it was
    }
}

void TimeHistoryPanel::showHistory()
{
    const std::shared_ptr<const setup::AnalysisResult> result = m_result.lock();
    const bool offered = result && instantCount(*result) > 0;
    m_empty->setVisible(!offered);
    m_page->setVisible(offered);
    m_history.reset();
    if (!offered) {
        m_plot->clear();
        return;
    }
    if (m_node) {
        m_nodeEdit->setText(QString::number(*m_node));
        if (const auto node = result->mesh ? result->mesh->findNode(*m_node) : std::nullopt) {
            m_history = historyOf(*result, *node, quantity());
        }
    }
    m_export->setEnabled(m_history.has_value());
    QStringList notes;
    if (!m_history) {
        m_plot->clear();
        notes << tr("The mesh of this result has no node %1.").arg(m_node.value_or(0));
    } else {
        const QString unit = historyUnit(m_history->quantity, m_units);
        m_plot->setCurve(m_history->times, m_history->component(component()),
                         tr("%1 %2 of node %3 [%4]")
                             .arg(historyName(m_history->quantity), componentName(component()))
                             .arg(m_history->node)
                             .arg(unit),
                         unit);
        m_plot->setCursorAt(m_instant);
        if (m_history->quantity == HistoryQuantity::Reaction) {
            const auto node = result->mesh->findNode(*m_node);
            if (node && !std::ranges::binary_search(result->supported, *node)) {
                notes << tr("The node has no support: no reaction.");
            }
        } else if (std::get<core::TransientResult>(result->data).groundMotion) {
            notes << tr("Relative to the base.");
        }
    }
    m_note->setText(notes.join(QLatin1Char(' ')));
    m_note->setVisible(!notes.isEmpty());
    showReadout();
}

void TimeHistoryPanel::showReadout()
{
    if (!m_history || m_history->times.empty()) {
        m_readout->clear();
        return;
    }
    const auto at = static_cast<std::size_t>(
        std::clamp(m_instant, 0, static_cast<int>(m_history->times.size()) - 1));
    const Eigen::Vector3d& v = m_history->values[at];
    const double value =
        component() == HistoryComponent::Magnitude ? v.norm() : v[static_cast<int>(component())];
    m_readout->setText(tr("t = %1 s: %2 %3")
                           .arg(formatResult(m_history->times[at]), formatResult(value),
                                historyUnit(m_history->quantity, m_units)));
}

void TimeHistoryPanel::exportCsv()
{
    if (!m_history) {
        return;
    }
    const TimeHistory history = *m_history;
    const setup::UnitSystem units = m_units;
    const QString path = QFileDialog::getSaveFileName(
        this, tr("Export time history"), QStringLiteral("node_%1.csv").arg(history.node),
        tr("CSV files (*.csv)"));
    if (path.isEmpty()) {
        return;
    }
    if (const std::optional<QString> failure = writeFile(path, historyCsv(history, units))) {
        QMessageBox::warning(this, tr("Export time history"),
                             tr("%1 could not be written: %2").arg(path, *failure));
    }
}

} // namespace fem::app
