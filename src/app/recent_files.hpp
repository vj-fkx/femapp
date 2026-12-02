#pragma once

// Feature 014 (design §5; REQ-014-10): the projects opened or saved last,
// the last first, kept between sessions in QSettings. No widgets: the File
// menu builds its submenu from paths().

#include <QString>
#include <QStringList>

class QSettings;

namespace fem::app {

class RecentFiles
{
public:
    static constexpr int kDefaultSize = 10;

    // `settings` outlives this object.
    explicit RecentFiles(QSettings* settings, int size = kDefaultSize);

    // First in the list, without repeats: the same file by another spelling
    // (relative, "..", a link, the case on Windows) is the same entry.
    void add(const QString& path);
    // A file gone (chosen and not found) leaves the list.
    void remove(const QString& path);
    [[nodiscard]] QStringList paths() const;

    // The path as kept: canonical when the file exists, else absolute and
    // clean.
    [[nodiscard]] static QString normalized(const QString& path);

private:
    void store(const QStringList& paths);

    QSettings* m_settings = nullptr;
    int m_size = kDefaultSize;
};

} // namespace fem::app
