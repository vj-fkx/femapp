#include "dim_style_panel.hpp"

#include "dim_style_model.hpp"

#include <QHBoxLayout>
#include <QHeaderView>
#include <QPushButton>
#include <QTableView>
#include <QVBoxLayout>

namespace fem::app {

DimStylePanel::DimStylePanel(DimStyleModel* model, QWidget* parent)
    : QWidget(parent)
    , m_model(model)
    // NOLINTNEXTLINE(cppcoreguidelines-owning-memory): owned by its Qt parent.
    , m_view(new QTableView(this))
{
    m_view->setModel(m_model);
    m_view->setSelectionBehavior(QAbstractItemView::SelectRows);
    m_view->setSelectionMode(QAbstractItemView::SingleSelection);
    m_view->verticalHeader()->hide();
    m_view->horizontalHeader()->setSectionResizeMode(DimStyleModel::Name, QHeaderView::Stretch);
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
        if (m_model->addStyle()) {
            // The new style, last, ready to be renamed.
            const QModelIndex name = m_model->index(m_model->rowCount() - 1, DimStyleModel::Name);
            m_view->setCurrentIndex(name);
            m_view->edit(name);
        }
    });
    connect(remove, &QPushButton::clicked, this, [this] { m_model->deleteStyle(currentRow()); });
    connect(current, &QPushButton::clicked, this, [this] { m_model->setCurrent(currentRow()); });
}

int DimStylePanel::currentRow() const
{
    const QModelIndex index = m_view->currentIndex();
    return index.isValid() ? index.row() : -1;
}

} // namespace fem::app
