#pragma once

// Feature 018 (design §4.5; REQ-018-26): the dock of the dimension styles
// (DIMSTYLE): the table of the DimStyleModel and the buttons New, Delete
// and Set Current. As the LayerPanel.

#include <QWidget>

class QTableView;

namespace fem::app {

class DimStyleModel;

class DimStylePanel : public QWidget
{
    Q_OBJECT

public:
    explicit DimStylePanel(DimStyleModel* model, QWidget* parent = nullptr);

    [[nodiscard]] QTableView* view() const noexcept { return m_view; }

private:
    // The row of the current cell, or -1.
    [[nodiscard]] int currentRow() const;

    DimStyleModel* m_model;
    QTableView* m_view;
};

} // namespace fem::app
