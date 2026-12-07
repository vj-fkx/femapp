#include "layer_panel.hpp"

#include "layer_model.hpp"

#include <QColorDialog>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QPushButton>
#include <QTableView>
#include <QVBoxLayout>

namespace fem::app {

LayerPanel::LayerPanel(LayerModel* model, QWidget* parent)
    : QWidget(parent)
    , m_model(model)
    // NOLINTNEXTLINE(cppcoreguidelines-owning-memory): owned by its Qt parent.
    , m_view(new QTableView(this))
{
    m_view->setModel(m_model);
    m_view->setSelectionBehavior(QAbstractItemView::SelectRows);
    m_view->setSelectionMode(QAbstractItemView::SingleSelection);
    m_view->verticalHeader()->hide();
    m_view->horizontalHeader()->setSectionResizeMode(LayerModel::Name, QHeaderView::Stretch);
    m_view->setEditTriggers(QAbstractItemView::DoubleClicked | QAbstractItemView::EditKeyPressed);

    // NOLINTBEGIN(cppcoreguidelines-owning-memory): owned by their Qt parent.
    auto* add = new QPushButton(tr("&New"), this);
    auto* remove = new QPushButton(tr("&Delete"), this);
    auto* current = new QPushButton(tr("Set &Current"), this);
    auto* buttons = new QHBoxLayout;
    auto* layout = new QVBoxLayout(this);
    // NOLINTEND(cppcoreguidelines-owning-memory)
    buttons->addWidget(add);
    buttons->addWidget(remove);
    buttons->addWidget(current);
    buttons->addStretch();
    layout->addLayout(buttons);
    layout->addWidget(m_view);

    connect(add, &QPushButton::clicked, this, [this] {
        if (m_model->addLayer()) {
            // The new layer, last, ready to be renamed.
            const QModelIndex name = m_model->index(m_model->rowCount() - 1, LayerModel::Name);
            m_view->setCurrentIndex(name);
            m_view->edit(name);
        }
    });
    connect(remove, &QPushButton::clicked, this, [this] { m_model->deleteLayer(currentRow()); });
    connect(current, &QPushButton::clicked, this, [this] { m_model->setCurrent(currentRow()); });
    connect(m_view, &QTableView::doubleClicked, this, [this](const QModelIndex& index) {
        if (index.column() == LayerModel::ColorColumn) {
            pickColor(index.row());
        }
    });
}

int LayerPanel::currentRow() const
{
    const QModelIndex index = m_view->currentIndex();
    return index.isValid() ? index.row() : -1;
}

void LayerPanel::pickColor(int row)
{
    const auto before =
        m_model->data(m_model->index(row, LayerModel::ColorColumn), Qt::EditRole).value<QColor>();
    const QColor chosen = QColorDialog::getColor(before, this, tr("Layer Color"));
    if (chosen.isValid()) {
        m_model->setColor(row, chosen);
    }
}

} // namespace fem::app
