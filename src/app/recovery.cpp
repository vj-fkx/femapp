#include "recovery.hpp"

#include <QDir>
#include <QFile>
#include <QFileInfo>
#include <QJsonDocument>
#include <QJsonObject>
#include <QLockFile>
#include <QSaveFile>
#include <QStandardPaths>
#include <QTimer>
#include <QUuid>

#include <algorithm>
#include <utility>

namespace fem::app {

namespace {

const char* const kCopySuffix = ".femapp";
const char* const kSideSuffix = ".json";
const char* const kLockSuffix = ".lock";

} // namespace

struct Recovery::Adopted
{
    QString id;
    std::unique_ptr<QLockFile> lock;
};

Recovery::Recovery(QString folder, QObject* parent)
    : QObject(parent)
    , m_folder(std::move(folder))
    , m_id(QUuid::createUuid().toString(QUuid::WithoutBraces))
    , m_timer(new QTimer(this))
{
    connect(m_timer, &QTimer::timeout, this, [this] { emit due(path()); });
}

Recovery::~Recovery() = default;

QString Recovery::defaultFolder()
{
    return QStandardPaths::writableLocation(QStandardPaths::AppDataLocation) +
           QStringLiteral("/recovery");
}

void Recovery::setInterval(std::chrono::milliseconds interval)
{
    if (interval.count() <= 0) {
        m_timer->stop();
        return;
    }
    m_timer->start(interval);
}

std::chrono::milliseconds Recovery::interval() const
{
    return m_timer->isActive() ? m_timer->intervalAsDuration() : std::chrono::milliseconds{0};
}

QString Recovery::file(const QString& id, const char* suffix) const
{
    return m_folder + QLatin1Char('/') + id + QLatin1StringView(suffix);
}

QString Recovery::path() const
{
    return file(m_id, kCopySuffix);
}

bool Recovery::prepare(const QString& original)
{
    if (!m_lock) {
        if (!QDir().mkpath(m_folder)) {
            return false;
        }
        auto lock = std::make_unique<QLockFile>(file(m_id, kLockSuffix));
        // A session lives as long as it likes: the lock never goes stale by age.
        lock->setStaleLockTime(std::chrono::milliseconds{0});
        if (!lock->tryLock()) {
            return false;
        }
        m_lock = std::move(lock);
    }
    m_original = original;
    writeSide(original);
    return true;
}

void Recovery::setOriginal(const QString& original)
{
    if (m_lock && original != m_original) {
        m_original = original;
        writeSide(original);
    }
}

void Recovery::writeSide(const QString& original) const
{
    QSaveFile side(file(m_id, kSideSuffix));
    if (!side.open(QIODevice::WriteOnly)) {
        return;
    }
    const QJsonObject object{
        {QStringLiteral("original"), original},
        {QStringLiteral("saved"), QDateTime::currentDateTimeUtc().toString(Qt::ISODate)}};
    side.write(QJsonDocument(object).toJson());
    (void)side.commit();
}

void Recovery::removeFiles(const QString& id) const
{
    QFile::remove(file(id, kCopySuffix));
    QFile::remove(file(id, kSideSuffix));
}

void Recovery::discard()
{
    removeFiles(m_id);
    if (m_lock) {
        m_lock->unlock();
        m_lock.reset();
    }
    for (const auto& adopted : m_adopted) {
        removeFiles(adopted->id);
        adopted->lock->unlock();
    }
    m_adopted.clear();
}

std::vector<Recovery::Orphan> Recovery::orphans() const
{
    std::vector<Orphan> found;
    const QDir dir(m_folder);
    const QStringList copies =
        dir.entryList({QStringLiteral("*") + QLatin1StringView(kCopySuffix)}, QDir::Files);
    for (const QString& name : copies) {
        const QString id = QFileInfo(name).completeBaseName();
        const bool adopted = std::ranges::any_of(
            m_adopted, [&id](const std::unique_ptr<Adopted>& a) { return a->id == id; });
        if (id == m_id || adopted) {
            continue;
        }
        // Free: the session that held it is gone (a stale lock of a dead
        // process is taken over).
        QLockFile lock(file(id, kLockSuffix));
        lock.setStaleLockTime(std::chrono::milliseconds{0});
        if (!lock.tryLock()) {
            continue;
        }
        lock.unlock();

        Orphan orphan{.id = id,
                      .copy = file(id, kCopySuffix),
                      .original = {},
                      .saved = QFileInfo(file(id, kCopySuffix)).lastModified()};
        QFile side(file(id, kSideSuffix));
        if (side.open(QIODevice::ReadOnly)) {
            const QJsonObject object = QJsonDocument::fromJson(side.readAll()).object();
            orphan.original = object.value(QStringLiteral("original")).toString();
            const QDateTime saved = QDateTime::fromString(
                object.value(QStringLiteral("saved")).toString(), Qt::ISODate);
            if (saved.isValid()) {
                orphan.saved = saved;
            }
        }
        found.push_back(std::move(orphan));
    }
    std::ranges::sort(found, [](const Orphan& a, const Orphan& b) { return a.saved > b.saved; });
    return found;
}

bool Recovery::adopt(const Orphan& orphan)
{
    auto lock = std::make_unique<QLockFile>(file(orphan.id, kLockSuffix));
    lock->setStaleLockTime(std::chrono::milliseconds{0});
    if (!lock->tryLock()) {
        return false;
    }
    m_adopted.push_back(
        std::make_unique<Adopted>(Adopted{.id = orphan.id, .lock = std::move(lock)}));
    return true;
}

void Recovery::remove(const Orphan& orphan) const
{
    QLockFile lock(file(orphan.id, kLockSuffix));
    lock.setStaleLockTime(std::chrono::milliseconds{0});
    if (lock.tryLock()) {
        removeFiles(orphan.id);
        lock.unlock();
    }
}

} // namespace fem::app
