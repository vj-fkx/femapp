#pragma once

// Feature 019 (design §5.10; REQ-019-33, 34): the UCS of the drawing as a
// table: the World, the named UCS and, when the current one is neither, an
// "Unnamed" row; the current row in bold. The name of a named UCS is
// edited here; its origin and axes are only shown. Renaming and deleting
// go through the checks of geom (renameUcs, deleteUcs) and, accepted, are
// one step of the shared undo stack; refused, they are told by `refused`.
// Making one current goes to the command session (UCS World or Named
// Restore), out of the undo as the UCS command (REQ-019-11).

#include <fem/geom/drawing.hpp>
#include <fem/geom/ucs.hpp>

#include <QAbstractTableModel>
#include <QString>

#include <cstdint>
#include <functional>
#include <optional>
#include <vector>

class QUndoStack;

namespace fem::app {

class UcsModel : public QAbstractTableModel
{
    Q_OBJECT

public:
    enum Column : std::uint8_t { Name, Origin, AxisX, AxisY, ColumnCount };

    // Makes the named UCS current, or the World for none.
    using MakeCurrent = std::function<void(std::optional<geom::UcsId>)>;

    // The drawing and the stack must outlive the model. The model follows
    // the stack by itself; refresh() is for a current UCS changed or a
    // drawing replaced outside it.
    UcsModel(geom::Drawing& drawing, QUndoStack* undo, MakeCurrent makeCurrent,
             QObject* parent = nullptr);

    [[nodiscard]] int rowCount(const QModelIndex& parent = {}) const override;
    [[nodiscard]] int columnCount(const QModelIndex& parent = {}) const override;
    [[nodiscard]] QVariant data(const QModelIndex& index, int role) const override;
    [[nodiscard]] QVariant headerData(int section, Qt::Orientation orientation,
                                      int role) const override;
    [[nodiscard]] Qt::ItemFlags flags(const QModelIndex& index) const override;
    // The name of a named UCS (EditRole).
    bool setData(const QModelIndex& index, const QVariant& value, int role) override;

    // The panel's buttons; false when refused (and `refused` was emitted).
    bool deleteUcs(int row);
    bool setCurrent(int row);
    // The row of the current UCS.
    [[nodiscard]] int currentRow() const;
    // The named UCS of a row; none for the World and the Unnamed rows.
    [[nodiscard]] std::optional<geom::UcsId> ucsAt(int row) const;

    // The table again after the UCS changed.
    void refresh();

    [[nodiscard]] static QString refusalText(geom::UcsRefusal refusal);

signals:
    // A change was refused; nothing changed.
    void refused(const QString& message);

private:
    enum class RowKind : std::uint8_t { World, Named, Unnamed };
    struct Row
    {
        RowKind kind = RowKind::World;
        geom::UcsId id{};
    };
    [[nodiscard]] std::optional<Row> rowAt(int row) const;
    [[nodiscard]] geom::Ucs ucsOf(const Row& row) const;
    [[nodiscard]] std::vector<Row> rowsNow() const;
    bool push(const tl::expected<geom::DrawingEdit, geom::UcsRefusal>& edit, const QString& text);

    geom::Drawing& m_drawing;
    QUndoStack* m_undo;
    MakeCurrent m_makeCurrent;
    std::vector<Row> m_rows;
};

} // namespace fem::app
