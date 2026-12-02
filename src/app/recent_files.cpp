#include "recent_files.hpp"

#include <QDir>
#include <QFileInfo>
#include <QSettings>
#include <QVariant>

#include <algorithm>

namespace fem::app {

namespace {

const QString kKey = QStringLiteral("project/recentFiles");

// Paths on Windows and macOS (by default) do not tell the case apart.
#if defined(Q_OS_WIN) || defined(Q_OS_MACOS)
constexpr Qt::CaseSensitivity kPathCase = Qt::CaseInsensitive;
#else
constexpr Qt::CaseSensitivity kPathCase = Qt::CaseSensitive;
#endif

bool samePath(const QString& a, const QString& b)
{
    return a.compare(b, kPathCase) == 0;
}

} // namespace

RecentFiles::RecentFiles(QSettings* settings, int size)
    : m_settings(settings)
    , m_size(std::max(size, 1))
{}

QString RecentFiles::normalized(const QString& path)
{
    const QFileInfo info(path);
    const QString canonical = info.canonicalFilePath();
    return canonical.isEmpty() ? QDir::cleanPath(info.absoluteFilePath()) : canonical;
}

void RecentFiles::add(const QString& path)
{
    if (path.isEmpty()) {
        return;
    }
    const QString kept = normalized(path);
    QStringList list = paths();
    list.removeIf([&kept](const QString& p) { return samePath(p, kept); });
    list.prepend(kept);
    store(list);
}

void RecentFiles::remove(const QString& path)
{
    const QString kept = normalized(path);
    QStringList list = paths();
    // Also the spelling given: a file gone has no canonical path any more.
    list.removeIf(
        [&kept, &path](const QString& p) { return samePath(p, kept) || samePath(p, path); });
    store(list);
}

QStringList RecentFiles::paths() const
{
    if (m_settings == nullptr) {
        return {};
    }
    QStringList list = m_settings->value(kKey).toStringList();
    list.removeAll(QString());
    if (list.size() > m_size) {
        list.resize(m_size);
    }
    return list;
}

void RecentFiles::store(const QStringList& paths)
{
    if (m_settings == nullptr) {
        return;
    }
    QStringList list = paths;
    if (list.size() > m_size) {
        list.resize(m_size);
    }
    m_settings->setValue(kKey, list);
}

} // namespace fem::app
