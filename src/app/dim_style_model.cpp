#include "dim_style_model.hpp"

#include "drawing_undo_command.hpp"
#include "engine_text.hpp"

#include <QUndoStack>

#include <algorithm>
#include <cstddef>
#include <iterator>
#include <string>
#include <utility>

namespace fem::app {

namespace {

std::vector<geom::DimStyleId> idsOf(const geom::Drawing& drawing)
{
    std::vector<geom::DimStyleId> ids;
    ids.reserve(drawing.dimStyles().size());
    for (const geom::DimStyle& style : drawing.dimStyles()) {
        ids.push_back(style.id);
    }
    return ids;
}

// The number of a column, by reference to its member.
double* numberOf(geom::DimStyle& style, int column)
{
    switch (column) {
    case DimStyleModel::TextHeight:
        return &style.textHeight;
    case DimStyleModel::ArrowSize:
        return &style.arrowSize;
    case DimStyleModel::ExtensionOffset:
        return &style.extensionOffset;
    case DimStyleModel::ExtensionBeyond:
        return &style.extensionBeyond;
    case DimStyleModel::TextGap:
        return &style.textGap;
    case DimStyleModel::Scale:
        return &style.scale;
    default:
        return nullptr;
    }
}

int* placesOf(geom::DimStyle& style, int column)
{
    switch (column) {
    case DimStyleModel::Decimals:
        return &style.decimals;
    case DimStyleModel::AngleDecimals:
        return &style.angleDecimals;
    default:
        return nullptr;
    }
}

std::string* textOf(geom::DimStyle& style, int column)
{
    switch (column) {
    case DimStyleModel::Name:
        return &style.name;
    case DimStyleModel::Prefix:
        return &style.prefix;
    case DimStyleModel::Suffix:
        return &style.suffix;
    default:
        return nullptr;
    }
}

} // namespace

DimStyleModel::DimStyleModel(geom::Drawing& drawing, QUndoStack* undo, QObject* parent)
    : QAbstractTableModel(parent)
    , m_drawing(drawing)
    , m_undo(undo)
    , m_ids(idsOf(drawing))
{
    // Every step done or undone, by the panel or by anyone else.
    connect(m_undo, &QUndoStack::indexChanged, this, &DimStyleModel::refresh);
}

int DimStyleModel::rowCount(const QModelIndex& parent) const
{
    return parent.isValid() ? 0 : static_cast<int>(m_ids.size());
}

int DimStyleModel::columnCount(const QModelIndex& parent) const
{
    return parent.isValid() ? 0 : ColumnCount;
}

const geom::DimStyle* DimStyleModel::styleOfRow(int row) const
{
    if (row < 0 || row >= rowCount()) {
        return nullptr;
    }
    return m_drawing.findDimStyle(m_ids[static_cast<std::size_t>(row)]);
}

geom::DimStyleId DimStyleModel::styleAt(int row) const
{
    const geom::DimStyle* style = styleOfRow(row);
    return style ? style->id : geom::DimStyleId{};
}

int DimStyleModel::rowOf(geom::DimStyleId id) const
{
    const auto found = std::ranges::find(m_ids, id);
    return found == m_ids.end() ? -1 : static_cast<int>(std::distance(m_ids.begin(), found));
}

QVariant DimStyleModel::data(const QModelIndex& index, int role) const
{
    const geom::DimStyle* found = styleOfRow(index.row());
    if (!found) {
        return {};
    }
    geom::DimStyle style = *found;
    const int column = index.column();
    const auto checked = [](bool on) { return on ? Qt::Checked : Qt::Unchecked; };
    if (column == Current) {
        return role == Qt::CheckStateRole
                   ? QVariant(checked(style.id == m_drawing.currentDimStyle()))
                   : QVariant();
    }
    if (column == TextAbove) {
        return role == Qt::CheckStateRole ? QVariant(checked(style.textAbove)) : QVariant();
    }
    if (role != Qt::DisplayRole && role != Qt::EditRole) {
        return {};
    }
    if (const double* number = numberOf(style, column)) {
        return *number;
    }
    if (const int* places = placesOf(style, column)) {
        return *places;
    }
    if (const std::string* text = textOf(style, column)) {
        return QString::fromStdString(*text);
    }
    return {};
}

QVariant DimStyleModel::headerData(int section, Qt::Orientation orientation, int role) const
{
    if (orientation != Qt::Horizontal || role != Qt::DisplayRole) {
        return {};
    }
    switch (section) {
    case Current:
        return tr("Current");
    case Name:
        return tr("Name");
    case TextHeight:
        return tr("Text height");
    case ArrowSize:
        return tr("Arrow size");
    case ExtensionOffset:
        return tr("Extension offset");
    case ExtensionBeyond:
        return tr("Extension beyond");
    case TextGap:
        return tr("Text gap");
    case Decimals:
        return tr("Decimals");
    case AngleDecimals:
        return tr("Angle decimals");
    case Scale:
        return tr("Scale");
    case Prefix:
        return tr("Prefix");
    case Suffix:
        return tr("Suffix");
    case TextAbove:
        return tr("Text above");
    default:
        return {};
    }
}

Qt::ItemFlags DimStyleModel::flags(const QModelIndex& index) const
{
    if (!styleOfRow(index.row())) {
        return Qt::NoItemFlags;
    }
    Qt::ItemFlags flags = Qt::ItemIsSelectable | Qt::ItemIsEnabled;
    switch (index.column()) {
    case Current:
    case TextAbove:
        flags |= Qt::ItemIsUserCheckable;
        break;
    case Name:
        // REQ-018-27: the "Standard" keeps its name.
        if (styleAt(index.row()) != geom::DimStyleId{}) {
            flags |= Qt::ItemIsEditable;
        }
        break;
    default:
        flags |= Qt::ItemIsEditable;
        break;
    }
    return flags;
}

bool DimStyleModel::setData(const QModelIndex& index, const QVariant& value, int role)
{
    const geom::DimStyle* style = styleOfRow(index.row());
    if (!style) {
        return false;
    }
    const int column = index.column();
    const bool on = value.toInt() == Qt::Checked;
    geom::DimStyle changed = *style;
    if (column == Current) {
        // Only a style can be made current: unchecking the current is nothing.
        return role == Qt::CheckStateRole && on && setCurrent(index.row());
    }
    // TextAbove is checked; the others are typed.
    if (role != (column == TextAbove ? Qt::CheckStateRole : Qt::EditRole)) {
        return false;
    }
    bool ok = true;
    if (column == TextAbove) {
        changed.textAbove = on;
    } else if (double* number = numberOf(changed, column)) {
        *number = value.toDouble(&ok);
    } else if (int* places = placesOf(changed, column)) {
        *places = value.toInt(&ok);
    } else if (std::string* text = textOf(changed, column)) {
        *text = value.toString().toStdString();
    } else {
        return false;
    }
    if (!ok) {
        emit refused(refusalText({.reason = geom::DimStyleRefusal::OutOfRange}));
        return false;
    }
    return push(geom::changeDimStyle(m_drawing, changed), tr("change dimension style"));
}

bool DimStyleModel::addStyle()
{
    std::string name;
    for (int n = 1;; ++n) {
        name = engineText("Style").toStdString() + std::to_string(n);
        if (!m_drawing.findDimStyle(name)) {
            break;
        }
    }
    return push(geom::addDimStyle(m_drawing, name), tr("new dimension style"));
}

bool DimStyleModel::deleteStyle(int row)
{
    const geom::DimStyle* style = styleOfRow(row);
    if (!style) {
        return false;
    }
    return push(geom::deleteDimStyle(m_drawing, style->id), tr("delete dimension style"));
}

bool DimStyleModel::setCurrent(int row)
{
    const geom::DimStyle* style = styleOfRow(row);
    if (!style) {
        return false;
    }
    if (style->id == m_drawing.currentDimStyle()) {
        return true;
    }
    return push(geom::setCurrentDimStyle(m_drawing, style->id), tr("set current dimension style"));
}

bool DimStyleModel::push(const tl::expected<geom::DrawingEdit, geom::DimStyleProblem>& edit,
                         const QString& text)
{
    if (!edit) {
        emit refused(refusalText(edit.error()));
        return false;
    }
    if (edit->empty()) {
        return true;
    }
    // REQ-018-26: one step, with the dimensions of the style; applied by
    // the push. The stack's indexChanged refreshes the table and the
    // viewport.
    // NOLINTNEXTLINE(cppcoreguidelines-owning-memory): the stack takes it.
    m_undo->push(new DrawingUndoCommand(m_drawing, *edit, text, false));
    return true;
}

void DimStyleModel::refresh()
{
    std::vector<geom::DimStyleId> ids = idsOf(m_drawing);
    if (ids == m_ids) {
        if (!m_ids.empty()) {
            emit dataChanged(index(0, 0), index(rowCount() - 1, ColumnCount - 1));
        }
        return;
    }
    beginResetModel();
    m_ids = std::move(ids);
    endResetModel();
}

QString DimStyleModel::refusalText(const geom::DimStyleProblem& problem)
{
    switch (problem.reason) {
    case geom::DimStyleRefusal::EmptyName:
        return tr("A dimension style needs a name.");
    case geom::DimStyleRefusal::NameTaken:
        return tr("Another dimension style already has that name.");
    case geom::DimStyleRefusal::Standard:
        return tr("The style \"Standard\" cannot be renamed or deleted.");
    case geom::DimStyleRefusal::Current:
        return tr("The current dimension style cannot be deleted.");
    case geom::DimStyleRefusal::InUse:
        return tr("The style has %n dimension(s) and cannot be deleted.", nullptr,
                  static_cast<int>(problem.dimensions));
    case geom::DimStyleRefusal::OutOfRange:
        return tr("The value is out of its range.");
    case geom::DimStyleRefusal::UnknownStyle:
        return tr("The dimension style no longer exists.");
    }
    return {};
}

} // namespace fem::app
