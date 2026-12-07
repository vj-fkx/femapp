#pragma once

// Feature 016 (design §5.10; REQ-016-24): the dock of the layers: the
// table of the LayerModel and the buttons New, Delete and Set Current. A
// double click on the color picks another with a QColorDialog.

#include <QWidget>

class QTableView;

namespace fem::app {

class LayerModel;

class LayerPanel : public QWidget
{
    Q_OBJECT

public:
    explicit LayerPanel(LayerModel* model, QWidget* parent = nullptr);

    [[nodiscard]] QTableView* view() const noexcept { return m_view; }

private:
    // The row of the current cell, or -1.
    [[nodiscard]] int currentRow() const;
    void pickColor(int row);

    LayerModel* m_model;
    QTableView* m_view;
};

} // namespace fem::app
