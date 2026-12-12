#include "ucs_model.hpp"

#include "drawing_undo_command.hpp"
#include "fields.hpp"

#include <QFont>
#include <QUndoStack>

#include <algorithm>
#include <cstddef>
#include <utility>

namespace fem::app {

namespace {

// The tolerance of "the current UCS is this one".
constexpr double kSameUcs = 1e-9;

bool same(const geom::Ucs& a, const geom::Ucs& b)
{
    return (a.origin - b.origin).norm() <= kSameUcs * std::max(1.0, a.origin.norm()) &&
           (a.x - b.x).norm() <= kSameUcs && (a.y - b.y).norm() <= kSameUcs;
}

QString vectorText(const geom::Vec3& v)
{
    return QStringLiteral("(%1, %2, %3)")
        .arg(formatNumber(v.x()), formatNumber(v.y()), formatNumber(v.z()));
}

} // namespace

UcsModel::UcsModel(geom::Drawing& drawing, QUndoStack* undo, MakeCurrent makeCurrent,
                   QObject* parent)
    : QAbstractTableModel(parent)
    , m_drawing(drawing)
    , m_undo(undo)
    , m_makeCurrent(std::move(makeCurrent))
    , m_rows(rowsNow())
{
    // Every step done or undone, by the panel or by anyone else.
    connect(m_undo, &QUndoStack::indexChanged, this, &UcsModel::refresh);
}

std::vector<UcsModel::Row> UcsModel::rowsNow() const
{
    std::vector<Row> rows{{.kind = RowKind::World, .id = {}}};
    bool known = m_drawing.currentUcs().isWorld(kSameUcs);
    for (const geom::NamedUcs& named : m_drawing.namedUcs()) {
        rows.push_back({.kind = RowKind::Named, .id = named.id});
        known = known || same(named.ucs, m_drawing.currentUcs());
    }
    if (!known) {
        rows.push_back({.kind = RowKind::Unnamed, .id = {}});
    }
    return rows;
}

int UcsModel::rowCount(const QModelIndex& parent) const
{
    return parent.isValid() ? 0 : static_cast<int>(m_rows.size());
}

int UcsModel::columnCount(const QModelIndex& parent) const
{
    return parent.isValid() ? 0 : ColumnCount;
}

std::optional<UcsModel::Row> UcsModel::rowAt(int row) const
{
    if (row < 0 || row >= rowCount()) {
        return std::nullopt;
    }
    const Row r = m_rows[static_cast<std::size_t>(row)];
    if (r.kind == RowKind::Named && m_drawing.findUcs(r.id) == nullptr) {
        return std::nullopt;
    }
    return r;
}

geom::Ucs UcsModel::ucsOf(const Row& row) const
{
    switch (row.kind) {
    case RowKind::World:
        return {};
    case RowKind::Named:
        return m_drawing.findUcs(row.id)->ucs;
    case RowKind::Unnamed:
        return m_drawing.currentUcs();
    }
    return {};
}

std::optional<geom::UcsId> UcsModel::ucsAt(int row) const
{
    const auto r = rowAt(row);
    return r && r->kind == RowKind::Named ? std::optional(r->id) : std::nullopt;
}

int UcsModel::currentRow() const
{
    // A named one first: the World is also matched by a named World copy.
    const geom::Ucs& current = m_drawing.currentUcs();
    int found = -1;
    for (int row = 0; row < rowCount(); ++row) {
        const auto r = rowAt(row);
        if (r && (r->kind == RowKind::Unnamed || same(ucsOf(*r), current))) {
            if (found < 0 || r->kind != RowKind::World) {
                found = row;
            }
            if (r->kind != RowKind::World) {
                break;
            }
        }
    }
    return found;
}

QVariant UcsModel::data(const QModelIndex& index, int role) const
{
    const auto r = rowAt(index.row());
    if (!r) {
        return {};
    }
    if (role == Qt::FontRole) {
        QFont font;
        font.setBold(index.row() == currentRow());
        return font;
    }
    if (role != Qt::DisplayRole && role != Qt::EditRole) {
        return {};
    }
    const geom::Ucs ucs = ucsOf(*r);
    switch (index.column()) {
    case Name:
        if (r->kind == RowKind::World) {
            return tr("World");
        }
        if (r->kind == RowKind::Unnamed) {
            return tr("Unnamed");
        }
        return QString::fromStdString(m_drawing.findUcs(r->id)->name);
    case Origin:
        return vectorText(ucs.origin);
    case AxisX:
        return vectorText(ucs.x);
    case AxisY:
        return vectorText(ucs.y);
    default:
        return {};
    }
}

QVariant UcsModel::headerData(int section, Qt::Orientation orientation, int role) const
{
    if (orientation != Qt::Horizontal || role != Qt::DisplayRole) {
        return {};
    }
    switch (section) {
    case Name:
        return tr("Name");
    case Origin:
        return tr("Origin");
    case AxisX:
        return tr("X axis");
    case AxisY:
        return tr("Y axis");
    default:
        return {};
    }
}

Qt::ItemFlags UcsModel::flags(const QModelIndex& index) const
{
    const auto r = rowAt(index.row());
    if (!r) {
        return Qt::NoItemFlags;
    }
    Qt::ItemFlags flags = Qt::ItemIsSelectable | Qt::ItemIsEnabled;
    if (index.column() == Name && r->kind == RowKind::Named) {
        flags |= Qt::ItemIsEditable;
    }
    return flags;
}

bool UcsModel::setData(const QModelIndex& index, const QVariant& value, int role)
{
    const auto id = ucsAt(index.row());
    if (!id || index.column() != Name || role != Qt::EditRole) {
        return false;
    }
    return push(geom::renameUcs(m_drawing, *id, value.toString().toStdString()), tr("rename UCS"));
}

bool UcsModel::deleteUcs(int row)
{
    const auto r = rowAt(row);
    if (!r) {
        return false;
    }
    if (r->kind != RowKind::Named) {
        // REQ-019-34: only a named UCS is deleted.
        emit refused(r->kind == RowKind::World ? refusalText(geom::UcsRefusal::Reserved)
                                               : refusalText(geom::UcsRefusal::UnknownUcs));
        return false;
    }
    return push(geom::deleteUcs(m_drawing, r->id), tr("delete UCS"));
}

bool UcsModel::setCurrent(int row)
{
    const auto r = rowAt(row);
    if (!r) {
        return false;
    }
    if (r->kind == RowKind::Unnamed || row == currentRow()) {
        return true;
    }
    if (m_makeCurrent) {
        m_makeCurrent(r->kind == RowKind::Named ? std::optional(r->id) : std::nullopt);
    }
    refresh();
    return true;
}

bool UcsModel::push(const tl::expected<geom::DrawingEdit, geom::UcsRefusal>& edit,
                    const QString& text)
{
    if (!edit) {
        emit refused(refusalText(edit.error()));
        return false;
    }
    if (edit->empty()) {
        return true;
    }
    // REQ-019-34: one step; the stack's indexChanged refreshes the table.
    // NOLINTNEXTLINE(cppcoreguidelines-owning-memory): the stack takes it.
    m_undo->push(new DrawingUndoCommand(m_drawing, *edit, text, false));
    return true;
}

void UcsModel::refresh()
{
    beginResetModel();
    m_rows = rowsNow();
    endResetModel();
}

QString UcsModel::refusalText(geom::UcsRefusal refusal)
{
    switch (refusal) {
    case geom::UcsRefusal::EmptyName:
        return tr("A UCS needs a name.");
    case geom::UcsRefusal::BadName:
        return tr("A UCS name cannot have < > / \\ \" : ; ? * | , = ` nor control characters.");
    case geom::UcsRefusal::NameTaken:
        return tr("Another UCS has that name.");
    case geom::UcsRefusal::Reserved:
        return tr("The World is not a named UCS: it cannot be renamed nor deleted.");
    case geom::UcsRefusal::UnknownUcs:
        return tr("That UCS is not saved under a name.");
    }
    return {};
}

} // namespace fem::app
