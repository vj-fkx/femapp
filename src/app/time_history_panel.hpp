#pragma once

// Feature 034 (REQ-034-16): the Time History dock: the displacement, the
// velocity, the acceleration or the reaction of a node over the instants of
// the transient result shown, with the instant and the largest value marked,
// and their export to CSV.

#include "time_history.hpp"

#include <fem/setup/analysis.hpp>
#include <fem/setup/document.hpp>

#include <QWidget>

#include <memory>
#include <optional>

class QComboBox;
class QLabel;
class QLineEdit;
class QPushButton;

namespace fem::app {

class ModelController;
class TimePlot;

class TimeHistoryPanel : public QWidget
{
    Q_OBJECT

public:
    explicit TimeHistoryPanel(ModelController* controller, QWidget* parent = nullptr);

    // The result shown in the Results dock and its instant; a text instead
    // of the plot when it is not a transient one.
    void showResult(setup::ItemId item, int instant);
    // The node by its external number. The first time, the one that moves
    // the most.
    void setNode(core::ExternalId node);
    [[nodiscard]] std::optional<core::ExternalId> node() const noexcept { return m_node; }
    // What is plotted; nullopt without a transient result or the node.
    [[nodiscard]] const std::optional<TimeHistory>& history() const noexcept { return m_history; }

signals:
    // An instant chosen in the plot.
    void instantChosen(int instant);

private:
    void refresh(); // the result again, if it changed
    void showHistory();
    void showReadout();
    void nodeEdited();
    void exportCsv();
    [[nodiscard]] HistoryQuantity quantity() const;
    [[nodiscard]] HistoryComponent component() const;

    ModelController* m_controller = nullptr;
    std::optional<setup::ItemId> m_item;
    int m_instant = 0;
    std::weak_ptr<const setup::AnalysisResult> m_result; // plotted
    setup::UnitSystem m_units{};
    std::optional<core::ExternalId> m_node;
    std::optional<TimeHistory> m_history;
    QLabel* m_empty = nullptr;
    QWidget* m_page = nullptr; // the rest
    QLineEdit* m_nodeEdit = nullptr;
    QComboBox* m_quantity = nullptr;
    QComboBox* m_component = nullptr;
    QPushButton* m_export = nullptr;
    QLabel* m_readout = nullptr;
    QLabel* m_note = nullptr;
    TimePlot* m_plot = nullptr;
};

} // namespace fem::app
