#pragma once

// Feature 016 (design §5.10; REQ-016-24, 27, 38): the layers of the drawing
// as a table: current, name, visible, locked and color. Every change goes
// through the checks of geom (addLayer, renameLayer, ...) and, accepted, is
// one step of the shared undo stack; refused, it is told by `refused`.

#include <fem/geom/drawing.hpp>

#include <QAbstractTableModel>
#include <QColor>
#include <QString>

#include <cstdint>
#include <vector>

class QUndoStack;

namespace fem::app {

class LayerModel : public QAbstractTableModel
{
    Q_OBJECT

public:
    enum Column : std::uint8_t { Current, Name, Visible, Locked, ColorColumn, ColumnCount };

    // The drawing and the stack must outlive the model. The model follows
    // the stack by itself; refresh() is for a drawing replaced outside it.
    LayerModel(geom::Drawing& drawing, QUndoStack* undo, QObject* parent = nullptr);

    [[nodiscard]] int rowCount(const QModelIndex& parent = {}) const override;
    [[nodiscard]] int columnCount(const QModelIndex& parent = {}) const override;
    [[nodiscard]] QVariant data(const QModelIndex& index, int role) const override;
    [[nodiscard]] QVariant headerData(int section, Qt::Orientation orientation,
                                      int role) const override;
    [[nodiscard]] Qt::ItemFlags flags(const QModelIndex& index) const override;
    // Name (EditRole), Current, Visible and Locked (CheckStateRole) and
    // ColorColumn (EditRole, a QColor).
    bool setData(const QModelIndex& index, const QVariant& value, int role) override;

    // The panel's buttons; false when refused (and `refused` was emitted).
    // A new layer is called "LayerN", the first N free; its row is the last.
    bool addLayer();
    bool deleteLayer(int row);
    bool setCurrent(int row);
    bool setColor(int row, const QColor& color);

    [[nodiscard]] geom::LayerId layerAt(int row) const;
    [[nodiscard]] int rowOf(geom::LayerId id) const;
    // The table again after the layers changed (an undo, a restore).
    void refresh();

    // REQ-016-24, 38: why a change was refused, with the number of
    // entities of a layer that cannot be deleted.
    [[nodiscard]] static QString refusalText(const geom::LayerProblem& problem);

signals:
    // A change was refused; nothing changed.
    void refused(const QString& message);

private:
    [[nodiscard]] const geom::Layer* layerOfRow(int row) const;
    // Pushes the edit as one undo step, or tells the refusal.
    bool push(const tl::expected<geom::DrawingEdit, geom::LayerProblem>& edit, const QString& text);

    geom::Drawing& m_drawing;
    QUndoStack* m_undo;
    std::vector<geom::LayerId> m_ids; // the rows shown
};

} // namespace fem::app
