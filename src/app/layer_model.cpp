#include "layer_model.hpp"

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

QColor toQColor(geom::Color color)
{
    return {color.r, color.g, color.b};
}

geom::Color toColor(const QColor& color)
{
    const QColor rgb = color.toRgb();
    return {.r = static_cast<std::uint8_t>(rgb.red()),
            .g = static_cast<std::uint8_t>(rgb.green()),
            .b = static_cast<std::uint8_t>(rgb.blue())};
}

std::vector<geom::LayerId> idsOf(const geom::Drawing& drawing)
{
    std::vector<geom::LayerId> ids;
    ids.reserve(drawing.layers().size());
    for (const geom::Layer& layer : drawing.layers()) {
        ids.push_back(layer.id);
    }
    return ids;
}

} // namespace

LayerModel::LayerModel(geom::Drawing& drawing, QUndoStack* undo, QObject* parent)
    : QAbstractTableModel(parent)
    , m_drawing(drawing)
    , m_undo(undo)
    , m_ids(idsOf(drawing))
{
    // Every step done or undone, by the panel or by anyone else.
    connect(m_undo, &QUndoStack::indexChanged, this, &LayerModel::refresh);
}

int LayerModel::rowCount(const QModelIndex& parent) const
{
    return parent.isValid() ? 0 : static_cast<int>(m_ids.size());
}

int LayerModel::columnCount(const QModelIndex& parent) const
{
    return parent.isValid() ? 0 : ColumnCount;
}

const geom::Layer* LayerModel::layerOfRow(int row) const
{
    if (row < 0 || row >= rowCount()) {
        return nullptr;
    }
    return m_drawing.findLayer(m_ids[static_cast<std::size_t>(row)]);
}

geom::LayerId LayerModel::layerAt(int row) const
{
    const geom::Layer* layer = layerOfRow(row);
    return layer ? layer->id : geom::LayerId{};
}

int LayerModel::rowOf(geom::LayerId id) const
{
    const auto found = std::ranges::find(m_ids, id);
    return found == m_ids.end() ? -1 : static_cast<int>(std::distance(m_ids.begin(), found));
}

QVariant LayerModel::data(const QModelIndex& index, int role) const
{
    const geom::Layer* layer = layerOfRow(index.row());
    if (!layer) {
        return {};
    }
    const auto checked = [](bool on) { return on ? Qt::Checked : Qt::Unchecked; };
    switch (index.column()) {
    case Current:
        if (role == Qt::CheckStateRole) {
            return checked(layer->id == m_drawing.currentLayer());
        }
        break;
    case Name:
        if (role == Qt::DisplayRole || role == Qt::EditRole) {
            return QString::fromStdString(layer->name);
        }
        break;
    case Visible:
        if (role == Qt::CheckStateRole) {
            return checked(layer->visible);
        }
        break;
    case Locked:
        if (role == Qt::CheckStateRole) {
            return checked(layer->locked);
        }
        break;
    case ColorColumn:
        if (role == Qt::DecorationRole || role == Qt::EditRole) {
            return toQColor(layer->color);
        }
        if (role == Qt::DisplayRole) {
            return QStringLiteral("%1, %2, %3")
                .arg(layer->color.r)
                .arg(layer->color.g)
                .arg(layer->color.b);
        }
        break;
    default:
        break;
    }
    return {};
}

QVariant LayerModel::headerData(int section, Qt::Orientation orientation, int role) const
{
    if (orientation != Qt::Horizontal || role != Qt::DisplayRole) {
        return {};
    }
    switch (section) {
    case Current:
        return tr("Current");
    case Name:
        return tr("Name");
    case Visible:
        return tr("Visible");
    case Locked:
        return tr("Locked");
    case ColorColumn:
        return tr("Color");
    default:
        return {};
    }
}

Qt::ItemFlags LayerModel::flags(const QModelIndex& index) const
{
    if (!layerOfRow(index.row())) {
        return Qt::NoItemFlags;
    }
    Qt::ItemFlags flags = Qt::ItemIsSelectable | Qt::ItemIsEnabled;
    switch (index.column()) {
    case Current:
    case Visible:
    case Locked:
        flags |= Qt::ItemIsUserCheckable;
        break;
    case Name:
        // REQ-016-24: the layer "0" keeps its name.
        if (layerAt(index.row()) != geom::LayerId{}) {
            flags |= Qt::ItemIsEditable;
        }
        break;
    default:
        break;
    }
    return flags;
}

bool LayerModel::setData(const QModelIndex& index, const QVariant& value, int role)
{
    const geom::Layer* layer = layerOfRow(index.row());
    if (!layer) {
        return false;
    }
    const bool on = value.toInt() == Qt::Checked;
    geom::Layer changed = *layer;
    switch (index.column()) {
    case Name:
        if (role != Qt::EditRole) {
            return false;
        }
        return push(geom::renameLayer(m_drawing, layer->id, value.toString().toStdString()),
                    tr("rename layer"));
    case Current:
        // Only a layer can be made current: unchecking the current is nothing.
        if (role != Qt::CheckStateRole || !on) {
            return false;
        }
        return setCurrent(index.row());
    case Visible:
        if (role != Qt::CheckStateRole) {
            return false;
        }
        changed.visible = on;
        return push(geom::changeLayer(m_drawing, changed), tr("change layer"));
    case Locked:
        if (role != Qt::CheckStateRole) {
            return false;
        }
        changed.locked = on;
        return push(geom::changeLayer(m_drawing, changed), tr("change layer"));
    case ColorColumn:
        if (role != Qt::EditRole || !value.canConvert<QColor>()) {
            return false;
        }
        return setColor(index.row(), value.value<QColor>());
    default:
        return false;
    }
}

bool LayerModel::addLayer()
{
    std::string name;
    for (int n = 1;; ++n) {
        name = engineText("Layer").toStdString() + std::to_string(n);
        if (!m_drawing.findLayer(name)) {
            break;
        }
    }
    return push(geom::addLayer(m_drawing, name, geom::Color{}), tr("new layer"));
}

bool LayerModel::deleteLayer(int row)
{
    const geom::Layer* layer = layerOfRow(row);
    if (!layer) {
        return false;
    }
    return push(geom::deleteLayer(m_drawing, layer->id), tr("delete layer"));
}

bool LayerModel::setCurrent(int row)
{
    const geom::Layer* layer = layerOfRow(row);
    if (!layer) {
        return false;
    }
    if (layer->id == m_drawing.currentLayer()) {
        return true;
    }
    return push(geom::setCurrentLayer(m_drawing, layer->id), tr("set current layer"));
}

bool LayerModel::setColor(int row, const QColor& color)
{
    const geom::Layer* layer = layerOfRow(row);
    if (!layer || !color.isValid()) {
        return false;
    }
    geom::Layer changed = *layer;
    changed.color = toColor(color);
    return push(geom::changeLayer(m_drawing, changed), tr("change layer"));
}

bool LayerModel::push(const tl::expected<geom::DrawingEdit, geom::LayerProblem>& edit,
                      const QString& text)
{
    if (!edit) {
        emit refused(refusalText(edit.error()));
        return false;
    }
    if (edit->empty()) {
        return true;
    }
    // REQ-016-27: one step; applied by the push. The stack's indexChanged
    // refreshes the table and the viewport.
    // NOLINTNEXTLINE(cppcoreguidelines-owning-memory): the stack takes it.
    m_undo->push(new DrawingUndoCommand(m_drawing, *edit, text, false));
    return true;
}

void LayerModel::refresh()
{
    std::vector<geom::LayerId> ids = idsOf(m_drawing);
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

QString LayerModel::refusalText(const geom::LayerProblem& problem)
{
    switch (problem.reason) {
    case geom::LayerRefusal::EmptyName:
        return tr("A layer needs a name.");
    case geom::LayerRefusal::NameTaken:
        return tr("Another layer already has that name.");
    case geom::LayerRefusal::LayerZero:
        return tr("The layer \"0\" cannot be renamed or deleted.");
    case geom::LayerRefusal::HasEntities:
        return tr("The layer has %n entity(ies) and cannot be deleted.", nullptr,
                  static_cast<int>(problem.entities));
    case geom::LayerRefusal::CurrentLayer:
        return tr("The current layer cannot be deleted, hidden or locked.");
    case geom::LayerRefusal::UnknownLayer:
        return tr("The layer no longer exists.");
    }
    return {};
}

} // namespace fem::app
