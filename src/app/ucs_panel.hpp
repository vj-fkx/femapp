#pragma once

// Feature 019 (design §5.10; REQ-019-33): the dock of the UCS: the table
// of the UcsModel and the buttons Set Current and Delete. As the
// DimStylePanel.

#include <QWidget>

class QTableView;

namespace fem::app {

class UcsModel;

class UcsPanel : public QWidget
{
    Q_OBJECT

public:
    explicit UcsPanel(UcsModel* model, QWidget* parent = nullptr);

    [[nodiscard]] QTableView* view() const noexcept { return m_view; }

private:
    // The row of the current cell, or -1.
    [[nodiscard]] int currentRow() const;

    UcsModel* m_model;
    QTableView* m_view;
};

} // namespace fem::app
