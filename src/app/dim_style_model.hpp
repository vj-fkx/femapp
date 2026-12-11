#pragma once

// Feature 018 (design §4.5; REQ-018-26, 27): the dimension styles of the
// drawing as a table: current, name and values. Every change goes through
// the checks of geom (addDimStyle, changeDimStyle, ...) and, accepted, is
// one step of the shared undo stack, with the dimensions of the style
// drawn again; refused, it is told by `refused`. As the LayerModel.

#include <fem/geom/dim_style.hpp>
#include <fem/geom/drawing.hpp>

#include <QAbstractTableModel>
#include <QString>

#include <cstdint>
#include <vector>

class QUndoStack;

namespace fem::app {

class DimStyleModel : public QAbstractTableModel
{
    Q_OBJECT

public:
    enum Column : std::uint8_t {
        Current,
        Name,
        TextHeight,
        ArrowSize,
        ExtensionOffset,
        ExtensionBeyond,
        TextGap,
        Decimals,
        AngleDecimals,
        Scale,
        Prefix,
        Suffix,
        TextAbove,
        ColumnCount
    };

    // The drawing and the stack must outlive the model. The model follows
    // the stack by itself; refresh() is for a drawing replaced outside it.
    DimStyleModel(geom::Drawing& drawing, QUndoStack* undo, QObject* parent = nullptr);

    [[nodiscard]] int rowCount(const QModelIndex& parent = {}) const override;
    [[nodiscard]] int columnCount(const QModelIndex& parent = {}) const override;
    [[nodiscard]] QVariant data(const QModelIndex& index, int role) const override;
    [[nodiscard]] QVariant headerData(int section, Qt::Orientation orientation,
                                      int role) const override;
    [[nodiscard]] Qt::ItemFlags flags(const QModelIndex& index) const override;
    // The name, the numbers and the texts (EditRole); Current and TextAbove
    // (CheckStateRole).
    bool setData(const QModelIndex& index, const QVariant& value, int role) override;

    // The panel's buttons; false when refused (and `refused` was emitted).
    // A new style, a copy of the current one, is called "StyleN", the first
    // N free; its row is the last.
    bool addStyle();
    bool deleteStyle(int row);
    bool setCurrent(int row);

    [[nodiscard]] geom::DimStyleId styleAt(int row) const;
    [[nodiscard]] int rowOf(geom::DimStyleId id) const;
    // The table again after the styles changed (an undo, a restore).
    void refresh();

    // REQ-018-27: why a change was refused, with the number of dimensions
    // of a style that cannot be deleted.
    [[nodiscard]] static QString refusalText(const geom::DimStyleProblem& problem);

signals:
    // A change was refused; nothing changed.
    void refused(const QString& message);

private:
    [[nodiscard]] const geom::DimStyle* styleOfRow(int row) const;
    // Pushes the edit as one undo step, or tells the refusal.
    bool push(const tl::expected<geom::DrawingEdit, geom::DimStyleProblem>& edit,
              const QString& text);

    geom::Drawing& m_drawing;
    QUndoStack* m_undo;
    std::vector<geom::DimStyleId> m_ids; // the rows shown
};

} // namespace fem::app
