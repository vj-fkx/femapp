#pragma once

// Feature 014 (design §5.8; REQ-014-13, 14): the recovery copy of this
// session, and the copies other sessions left behind when they ended
// abnormally. Each session has, in its folder:
//   <id>.femapp  the copy, always binary (REQ-014-20), written by the window;
//   <id>.json    the original file and the time of the copy;
//   <id>.lock    a QLockFile held while the session lives.
// A copy whose lock is free belongs to no live session: an orphan.

#include <QDateTime>
#include <QObject>
#include <QString>

#include <chrono>
#include <memory>
#include <vector>

class QLockFile;
class QTimer;

namespace fem::app {

class Recovery : public QObject
{
    Q_OBJECT

public:
    struct Orphan
    {
        QString id;
        QString copy;     // <id>.femapp
        QString original; // empty: an untitled project
        QDateTime saved;
    };

    static constexpr std::chrono::minutes kDefaultInterval{5};

    // `folder` is created when the first copy is prepared.
    explicit Recovery(QString folder, QObject* parent = nullptr);
    ~Recovery() override;
    Recovery(const Recovery&) = delete;
    Recovery& operator=(const Recovery&) = delete;
    Recovery(Recovery&&) = delete;
    Recovery& operator=(Recovery&&) = delete;

    // QStandardPaths::AppDataLocation/recovery.
    [[nodiscard]] static QString defaultFolder();

    // 0: off. due() every `interval` (REQ-014-13).
    void setInterval(std::chrono::milliseconds interval);
    [[nodiscard]] std::chrono::milliseconds interval() const;

    [[nodiscard]] QString folder() const { return m_folder; }
    // Where this session's copy is written.
    [[nodiscard]] QString path() const;
    // Before writing the copy: the lock is taken and the side file says
    // which file the copy is of. False when the folder cannot be used.
    [[nodiscard]] bool prepare(const QString& original);
    // REQ-014-14: the original file, kept in the side file once prepared.
    void setOriginal(const QString& original);
    // REQ-014-13: saved, discarded or closed: this session's copy goes, and
    // the orphans it adopted with it.
    void discard();

    // The copies whose lock is free, the newest first; never this session's.
    [[nodiscard]] std::vector<Orphan> orphans() const;
    // A recovered orphan: its lock is held so that no other session offers
    // it, and its files go at the next discard(). False when another
    // session took it first.
    [[nodiscard]] bool adopt(const Orphan& orphan);
    // An orphan the user discarded: its files go now.
    void remove(const Orphan& orphan) const;

signals:
    // Time for a copy: the window answers with a snapshot, when there are
    // unsaved changes and no job runs.
    void due(const QString& path);

private:
    struct Adopted;

    [[nodiscard]] QString file(const QString& id, const char* suffix) const;
    void writeSide(const QString& original) const;
    void removeFiles(const QString& id) const;

    QString m_folder;
    QString m_id;
    QTimer* m_timer = nullptr;
    std::unique_ptr<QLockFile> m_lock;
    QString m_original;
    std::vector<std::unique_ptr<Adopted>> m_adopted;
};

} // namespace fem::app
