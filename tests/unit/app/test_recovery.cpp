// Feature 014 (T22; design §5.8): the recovery copy of a session, its timer,
// its lock, and the copies of sessions that did not end normally
// (REQ-014-13, 14; AC-8).

#include "recovery.hpp"
#include "test_application.hpp"

#include <QDir>
#include <QEventLoop>
#include <QFile>
#include <QJsonDocument>
#include <QJsonObject>
#include <QTemporaryDir>
#include <QTimer>

#include <catch2/catch_test_macros.hpp>

#include <chrono>
#include <vector>

namespace {

using fem::app::Recovery;
using fem::app::test::application;
using namespace std::chrono_literals;

void writeFile(const QString& path, const QByteArray& bytes)
{
    QFile file(path);
    REQUIRE(file.open(QIODevice::WriteOnly));
    file.write(bytes);
}

// How many due() in `wait`.
int dueIn(Recovery& recovery, std::chrono::milliseconds wait)
{
    int count = 0;
    QEventLoop loop;
    QObject::connect(&recovery, &Recovery::due, &loop, [&](const QString& path) {
        CHECK(path == recovery.path());
        ++count;
    });
    QTimer::singleShot(wait, &loop, &QEventLoop::quit);
    loop.exec();
    return count;
}

// An orphan left by a session that died: a copy and its side file, no lock.
QString leaveOrphan(const QString& folder, const QString& id, const QString& original,
                    const QString& saved)
{
    REQUIRE(QDir().mkpath(folder));
    const QString copy = folder + QLatin1Char('/') + id + QStringLiteral(".femapp");
    writeFile(copy, "copy");
    const QJsonObject side{{QStringLiteral("original"), original},
                           {QStringLiteral("saved"), saved}};
    writeFile(folder + QLatin1Char('/') + id + QStringLiteral(".json"),
              QJsonDocument(side).toJson());
    return copy;
}

} // namespace

TEST_CASE("the timer asks for a copy at its interval", "[app][project][recovery]")
{
    application();
    const QTemporaryDir dir;
    REQUIRE(dir.isValid());
    Recovery recovery(dir.filePath(QStringLiteral("recovery")));
    CHECK(recovery.interval() == 0ms);
    CHECK(dueIn(recovery, 150ms) == 0);

    recovery.setInterval(50ms);
    CHECK(recovery.interval() == 50ms);
    CHECK(dueIn(recovery, 400ms) >= 2);
    // Off.
    recovery.setInterval(0ms);
    CHECK(dueIn(recovery, 150ms) == 0);
    // Nothing on the disk until a copy is prepared.
    CHECK_FALSE(QDir(recovery.folder()).exists());
}

TEST_CASE("a copy has its side file and lock, and goes when discarded", "[app][project][recovery]")
{
    application();
    const QTemporaryDir dir;
    REQUIRE(dir.isValid());
    const QString folder = dir.filePath(QStringLiteral("recovery"));
    Recovery recovery(folder);
    CHECK(recovery.path().startsWith(folder + QLatin1Char('/')));
    CHECK(recovery.path().endsWith(QStringLiteral(".femapp")));

    REQUIRE(recovery.prepare(QStringLiteral("C:/work/frame.femapp")));
    writeFile(recovery.path(), "copy"); // as the window does
    QString side = recovery.path();
    side.replace(QStringLiteral(".femapp"), QStringLiteral(".json"));
    QString lock = recovery.path();
    lock.replace(QStringLiteral(".femapp"), QStringLiteral(".lock"));
    CHECK(QFile::exists(lock));
    const auto read = [&side] {
        QFile file(side);
        REQUIRE(file.open(QIODevice::ReadOnly));
        return QJsonDocument::fromJson(file.readAll()).object();
    };
    CHECK(read().value(QStringLiteral("original")).toString() ==
          QStringLiteral("C:/work/frame.femapp"));
    CHECK(read().contains(QStringLiteral("saved")));
    recovery.setOriginal(QStringLiteral("C:/work/other.femapp.json"));
    CHECK(read().value(QStringLiteral("original")).toString() ==
          QStringLiteral("C:/work/other.femapp.json"));

    // A live session's copy is nobody's orphan.
    const Recovery other(folder);
    CHECK(other.orphans().empty());
    CHECK(recovery.orphans().empty());

    recovery.discard();
    CHECK_FALSE(QFile::exists(recovery.path()));
    CHECK_FALSE(QFile::exists(side));
    CHECK_FALSE(QFile::exists(lock));
    // And again, for the next changes.
    REQUIRE(recovery.prepare(QString()));
    CHECK(QFile::exists(lock));
}

TEST_CASE("the copies of a session that died are offered", "[app][project][recovery]")
{
    application();
    const QTemporaryDir dir;
    REQUIRE(dir.isValid());
    const QString folder = dir.filePath(QStringLiteral("recovery"));
    const QString older = leaveOrphan(folder, QStringLiteral("older"), QString(),
                                      QStringLiteral("2026-01-02T10:00:00Z"));
    const QString newer =
        leaveOrphan(folder, QStringLiteral("newer"), QStringLiteral("C:/work/frame.femapp.json"),
                    QStringLiteral("2026-03-04T10:00:00Z"));

    Recovery recovery(folder);
    REQUIRE(recovery.prepare(QString()));
    const std::vector<Recovery::Orphan> orphans = recovery.orphans();
    REQUIRE(orphans.size() == 2);
    // The newest first, with its original; this session's copy is not one.
    CHECK(orphans.at(0).id == QStringLiteral("newer"));
    CHECK(orphans.at(0).copy == newer);
    CHECK(orphans.at(0).original == QStringLiteral("C:/work/frame.femapp.json"));
    CHECK(orphans.at(0).saved.date().month() == 3);
    CHECK(orphans.at(1).copy == older);
    CHECK(orphans.at(1).original.isEmpty());

    // Adopted: another session does not offer it; it goes with the discard.
    REQUIRE(recovery.adopt(orphans.at(0)));
    Recovery another(folder);
    const std::vector<Recovery::Orphan> left = another.orphans();
    REQUIRE(left.size() == 1);
    CHECK(left.at(0).id == QStringLiteral("older"));
    CHECK_FALSE(another.adopt(orphans.at(0)));

    // Discarded by the user: gone now.
    another.remove(left.at(0));
    CHECK_FALSE(QFile::exists(older));
    CHECK(QFile::exists(newer));

    recovery.discard();
    CHECK_FALSE(QFile::exists(newer));
    CHECK(another.orphans().empty());
}
