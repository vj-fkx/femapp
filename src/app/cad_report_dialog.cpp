#include "cad_report_dialog.hpp"

#include <QDialogButtonBox>
#include <QLabel>
#include <QListWidget>
#include <QVBoxLayout>

namespace fem::app {

CadReportDialog::CadReportDialog(const QString& title, const QString& file,
                                 const QStringList& lines, QWidget* parent)
    : QDialog(parent)
{
    setWindowTitle(title);
    // NOLINTBEGIN(cppcoreguidelines-owning-memory): owned by this dialog.
    auto* layout = new QVBoxLayout(this);
    auto* name = new QLabel(file, this);
    name->setTextInteractionFlags(Qt::TextSelectableByMouse);
    layout->addWidget(name);
    m_list = new QListWidget(this);
    m_list->addItems(lines);
    m_list->setSelectionMode(QAbstractItemView::ExtendedSelection);
    layout->addWidget(m_list);
    auto* buttons = new QDialogButtonBox(QDialogButtonBox::Close, this);
    // NOLINTEND(cppcoreguidelines-owning-memory)
    connect(buttons, &QDialogButtonBox::rejected, this, &QDialog::reject);
    layout->addWidget(buttons);
    resize(520, 320);
}

QStringList CadReportDialog::lines() const
{
    QStringList out;
    for (int i = 0; i < m_list->count(); ++i) {
        out << m_list->item(i)->text();
    }
    return out;
}

} // namespace fem::app
