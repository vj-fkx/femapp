#include "ucs_panel.hpp"

#include "ucs_model.hpp"

#include <QHBoxLayout>
#include <QHeaderView>
#include <QPushButton>
#include <QTableView>
#include <QVBoxLayout>

namespace fem::app {

UcsPanel::UcsPanel(UcsModel* model, QWidget* parent)
    : QWidget(parent)
    , m_model(model)
    // NOLINTNEXTLINE(cppcoreguidelines-owning-memory): owned by its Qt parent.
    , m_view(new QTableView(this))
{
    m_view->setModel(m_model);
    m_view->setSelectionBehavior(QAbstractItemView::SelectRows);
    m_view->setSelectionMode(QAbstractItemView::SingleSelection);
    m_view->verticalHeader()->hide();
    m_view->horizontalHeader()->setSectionResizeMode(UcsModel::Name, QHeaderView::Stretch);
    m_view->setEditTriggers(QAbstractItemView::DoubleClicked | QAbstractItemView::EditKeyPressed);

    // NOLINTBEGIN(cppcoreguidelines-owning-memory): owned by their Qt parent.
    auto* current = new QPushButton(tr("Set &Current"), this);
    auto* remove = new QPushButton(tr("&Delete"), this);
    auto* buttons = new QHBoxLayout;
    auto* layout = new QVBoxLayout(this);
    // NOLINTEND(cppcoreguidelines-owning-memory)
    buttons->addWidget(current);
    buttons->addWidget(remove);
    buttons->addStretch();
    layout->addLayout(buttons);
    layout->addWidget(m_view);

    connect(current, &QPushButton::clicked, this, [this] { m_model->setCurrent(currentRow()); });
    connect(remove, &QPushButton::clicked, this, [this] { m_model->deleteUcs(currentRow()); });
}

int UcsPanel::currentRow() const
{
    const QModelIndex index = m_view->currentIndex();
    return index.isValid() ? index.row() : -1;
}

} // namespace fem::app
