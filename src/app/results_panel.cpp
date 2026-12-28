#include "results_panel.hpp"

#include "analysis_text.hpp"
#include "instant_bar.hpp"
#include "model_controller.hpp"
#include "result_display_settings.hpp"
#include "results_model.hpp"
#include "transient_ranges.hpp"

#include <QComboBox>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QItemSelectionModel>
#include <QLabel>
#include <QSignalBlocker>
#include <QStyledItemDelegate>
#include <QTableView>
#include <QUndoStack>
#include <QVBoxLayout>

#include <cstddef>
#include <memory>
#include <optional>
#include <utility>
#include <vector>

namespace fem::app {

namespace {

QString tableName(ResultsModel::Table table, bool modal)
{
    switch (table) {
    case ResultsModel::Table::Displacements:
        return ResultsPanel::tr("Displacements");
    case ResultsModel::Table::Reactions:
        return ResultsPanel::tr("Reactions");
    case ResultsModel::Table::BarForces:
        return ResultsPanel::tr("Bar forces");
    case ResultsModel::Table::ModeShape:
        return modal ? ResultsPanel::tr("Mode displacements") : ResultsPanel::tr("Buckling modes");
    case ResultsModel::Table::Modes:
        return ResultsPanel::tr("Modes"); // REQ-033-12
    case ResultsModel::Table::PlaneStresses:
        return ResultsPanel::tr("Plane stresses"); // REQ-024-17
    case ResultsModel::Table::SpringForces:
        return ResultsPanel::tr("Spring forces"); // REQ-024-20
    case ResultsModel::Table::SolidStresses:
        return ResultsPanel::tr("Solid stresses"); // REQ-025-24
    case ResultsModel::Table::ShellForces:
        return ResultsPanel::tr("Shell forces"); // REQ-035-12
    case ResultsModel::Table::ShellStresses:
        return ResultsPanel::tr("Shell stresses");
    }
    return {};
}

// REQ-012-19: the numbers of the tables as in the viewport.
class ResultsDelegate : public QStyledItemDelegate
{
public:
    using QStyledItemDelegate::QStyledItemDelegate;

    [[nodiscard]] QString displayText(const QVariant& value,
                                      const QLocale& /*locale*/) const override
    {
        return cellText(value);
    }
};

// The item of the current entry of the list of cases.
std::optional<setup::ItemId> currentItem(const QComboBox* cases)
{
    if (cases->currentIndex() < 0) {
        return std::nullopt;
    }
    return static_cast<setup::ItemId>(cases->currentData().toULongLong());
}

} // namespace

ResultsPanel::ResultsPanel(ModelController* controller, QWidget* parent)
    : QWidget(parent)
    , m_controller(controller)
{
    // NOLINTBEGIN(cppcoreguidelines-owning-memory): owned by this widget.
    auto* layout = new QVBoxLayout(this);
    auto* choices = new QHBoxLayout;
    m_model = new ResultsModel(this);
    m_cases = new QComboBox(this);
    m_tables = new QComboBox(this);
    m_modes = new QComboBox(this);
    m_stale =
        new QLabel(tr("Out of date: the model changed after this analysis. Run it again."), this);
    m_empty = new QLabel(tr("No results yet: run an analysis (Analysis > Run analysis)."), this);
    m_totals = new QLabel(this);
    m_instants = new InstantBar(this);
    m_view = new QTableView(this);
    // NOLINTEND(cppcoreguidelines-owning-memory)
    layout->setContentsMargins(4, 4, 4, 4);
    m_cases->setSizeAdjustPolicy(QComboBox::AdjustToContents);
    choices->addWidget(m_cases, 1);
    choices->addWidget(m_tables);
    choices->addWidget(m_modes);
    layout->addLayout(choices);
    m_stale->setWordWrap(true);
    m_stale->setStyleSheet(QStringLiteral("QLabel { color: #b35900; }"));
    m_empty->setWordWrap(true);
    layout->addWidget(m_empty);
    layout->addWidget(m_stale);
    m_totals->setWordWrap(true);
    m_totals->setTextInteractionFlags(Qt::TextSelectableByMouse);
    layout->addWidget(m_totals);
    m_instants->hide();
    layout->addWidget(m_instants);
    // NFR-011-04: a virtual model, rows of one height so that the view
    // need not measure them.
    m_view->setModel(m_model);
    // NOLINTNEXTLINE(cppcoreguidelines-owning-memory): owned by the view.
    m_view->setItemDelegate(new ResultsDelegate(m_view));
    m_view->setSelectionBehavior(QAbstractItemView::SelectRows);
    m_view->setSelectionMode(QAbstractItemView::ExtendedSelection);
    m_view->setEditTriggers(QAbstractItemView::NoEditTriggers);
    m_view->verticalHeader()->hide();
    m_view->verticalHeader()->setSectionResizeMode(QHeaderView::Fixed);
    m_view->horizontalHeader()->setSectionResizeMode(QHeaderView::Interactive);
    layout->addWidget(m_view, 1);

    connect(m_cases, &QComboBox::currentIndexChanged, this, &ResultsPanel::showResult);
    connect(m_tables, &QComboBox::currentIndexChanged, this, [this](int index) {
        if (index >= 0) {
            m_model->setTable(static_cast<ResultsModel::Table>(m_tables->itemData(index).toInt()));
            fillModes();
            selectModeRow();
        }
    });
    connect(m_modes, &QComboBox::currentIndexChanged, this, [this](int index) {
        if (index >= 0) {
            m_model->setMode(index);
            selectModeRow();
            emitChosen();
        }
    });
    connect(m_instants, &InstantBar::indexChosen, this, &ResultsPanel::showInstant);
    connect(m_view->selectionModel(), &QItemSelectionModel::selectionChanged, this,
            &ResultsPanel::selectionChanged);
    // REQ-011-16: the warning follows every change of what was analysed.
    connect(controller, &ModelController::resultsChanged, this, &ResultsPanel::refresh);
    connect(controller, &ModelController::documentChanged, this, &ResultsPanel::refresh);
    connect(controller, &ModelController::meshChanged, this, &ResultsPanel::refresh);
    connect(controller->undoStack(), &QUndoStack::indexChanged, this, &ResultsPanel::refresh);
    refresh();
}

void ResultsPanel::showItem(setup::ItemId item, int mode)
{
    const int at = m_cases->findData(QVariant::fromValue(static_cast<quint64>(item)));
    if (at < 0) {
        return;
    }
    m_cases->setCurrentIndex(at);
    if (m_model->isTransient()) {
        if (mode >= 0) {
            m_model->setMode(mode);
            m_instants->setIndex(m_model->mode());
        }
    } else if (mode >= 0 && mode < m_modes->count()) {
        m_modes->setCurrentIndex(mode);
    }
    emitChosen();
}

void ResultsPanel::showInstant(int instant)
{
    if (!m_model->isTransient()) {
        return;
    }
    m_model->setMode(instant);
    m_instants->setIndex(m_model->mode());
    emitChosen();
}

void ResultsPanel::setShellSide(core::ShellSide side)
{
    m_model->setShellSide(side);
}

// REQ-034-15: the times of the result shown. The playback stops when it is
// another result, not when the document around it changes.
void ResultsPanel::fillInstants()
{
    const std::optional<setup::ItemId> item = currentItem(m_cases);
    const std::shared_ptr<const setup::AnalysisResult> result =
        item ? m_controller->results().share(*item) : nullptr;
    const int count = result ? instantCount(*result) : 0;
    m_instants->setVisible(count > 0);
    if (count == 0) {
        m_timed.reset();
        m_instants->setTimes({}, 0);
        return;
    }
    if (m_timed.lock() != result) {
        m_timed = result;
        std::vector<double> times;
        times.reserve(static_cast<std::size_t>(count));
        for (int k = 0; k < count; ++k) {
            times.push_back(instantTime(*result, k).value_or(0.0));
        }
        m_instants->setTimes(std::move(times), m_model->mode());
    } else {
        m_instants->setIndex(m_model->mode());
    }
}

void ResultsPanel::refresh()
{
    const std::optional<setup::ItemId> was = currentItem(m_cases);
    {
        const QSignalBlocker block(m_cases);
        m_cases->clear();
        for (const setup::AnalysisResult& result : m_controller->results().all()) {
            m_cases->addItem(tr("%1 (%2)").arg(caseName(m_controller->document(), result.item),
                                               analysisTypeName(result.settings.type)),
                             QVariant::fromValue(static_cast<quint64>(result.item)));
        }
        const int at =
            was ? m_cases->findData(QVariant::fromValue(static_cast<quint64>(*was))) : -1;
        m_cases->setCurrentIndex(at >= 0 ? at : (m_cases->count() > 0 ? 0 : -1));
    }
    showResult();
}

void ResultsPanel::showResult()
{
    const std::optional<setup::ItemId> item = currentItem(m_cases);
    const setup::AnalysisResult* result = item ? m_controller->results().find(*item) : nullptr;
    m_model->setResult(result, m_controller->document().units());
    m_empty->setVisible(result == nullptr);
    m_cases->setEnabled(m_cases->count() > 0);
    m_stale->setVisible(result != nullptr &&
                        !setup::ResultSet::isCurrent(*result, m_controller->state()));
    const setup::Summary* modal = m_model->modalSummary();
    m_totals->setVisible(modal != nullptr);
    m_totals->setText(
        modal != nullptr
            ? modalTotalLines(*modal, m_controller->document().units()).join(QLatin1Char('\n'))
            : QString());
    fillTables();
    fillInstants();
    emitChosen();
}

void ResultsPanel::emitChosen()
{
    const std::optional<setup::ItemId> item = currentItem(m_cases);
    if (item && m_controller->results().find(*item) != nullptr) {
        emit resultChosen(static_cast<quint64>(*item),
                          m_model->modeCount() > 0 ? m_model->mode() : 0);
    }
}

void ResultsPanel::fillTables()
{
    const std::vector<ResultsModel::Table> tables = m_model->tables();
    {
        const QSignalBlocker block(m_tables);
        m_tables->clear();
        for (const ResultsModel::Table table : tables) {
            m_tables->addItem(tableName(table, m_model->modalSummary() != nullptr),
                              static_cast<int>(table));
        }
        // The table shown before, when this result has it.
        int at = m_tables->findData(static_cast<int>(m_model->table()));
        if (at < 0 && !tables.empty()) {
            at = 0;
            m_model->setTable(tables.front());
        }
        m_tables->setCurrentIndex(at);
    }
    m_tables->setEnabled(!tables.empty());
    fillModes();
    selectModeRow();
}

void ResultsPanel::fillModes()
{
    const QSignalBlocker block(m_modes);
    m_modes->clear();
    if (m_model->isTransient()) {
        m_modes->hide(); // the InstantBar instead: there may be thousands
        return;
    }
    // REQ-011-14: the factor of each mode in the list of the modes;
    // REQ-033-12: the frequency.
    const setup::Summary* modal = m_model->modalSummary();
    for (int mode = 0; mode < m_model->modeCount(); ++mode) {
        const double value = modal != nullptr
                                 ? modal->modal[static_cast<std::size_t>(mode)].frequency
                                 : m_model->factor(mode);
        m_modes->addItem((modal != nullptr ? tr("Mode %1: %2 Hz") : tr("Mode %1: factor %2"))
                             .arg(mode + 1)
                             .arg(QString::number(value, 'g', 4)));
    }
    m_modes->setCurrentIndex(m_model->modeCount() > 0 ? m_model->mode() : -1);
    m_modes->setVisible(m_model->table() == ResultsModel::Table::ModeShape &&
                        m_model->modeCount() > 0);
}

void ResultsPanel::selectModeRow()
{
    const bool modes = m_model->table() == ResultsModel::Table::Modes;
    m_view->setSelectionMode(modes ? QAbstractItemView::SingleSelection
                                   : QAbstractItemView::ExtendedSelection);
    if (modes && m_model->mode() < m_model->rowCount()) {
        m_view->selectRow(m_model->mode());
    }
}

void ResultsPanel::selectionChanged()
{
    // REQ-033-12: a row of the modes is the mode shown.
    if (m_model->table() == ResultsModel::Table::Modes) {
        const QModelIndexList rows = m_view->selectionModel()->selectedRows();
        if (!rows.isEmpty() && rows.front().row() != m_model->mode()) {
            m_modes->setCurrentIndex(rows.front().row());
        }
        return;
    }
    // REQ-011-15: shown in the viewport; the window says when the mesh shown
    // is not the model's.
    const NamedIds ids = m_model->idsOf(m_view->selectionModel()->selectedRows());
    if (!ids.elements.empty() || !ids.nodes.empty()) {
        emit idsRequested(ids);
    }
}

} // namespace fem::app
