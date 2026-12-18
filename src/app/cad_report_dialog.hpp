#pragma once

// Feature 020 (REQ-020-04): what an import or an export did, a line each.

#include <QDialog>
#include <QStringList>

class QListWidget;

namespace fem::app {

class CadReportDialog : public QDialog
{
    Q_OBJECT

public:
    CadReportDialog(const QString& title, const QString& file, const QStringList& lines,
                    QWidget* parent = nullptr);

    [[nodiscard]] QStringList lines() const;

private:
    QListWidget* m_list = nullptr;
};

} // namespace fem::app
