// Feature 014 (T17): the recent projects in QSettings (REQ-014-10; AC-6),
// in an INI file of a temporary folder.

#include "recent_files.hpp"

#include <QDir>
#include <QFile>
#include <QSettings>
#include <QString>
#include <QTemporaryDir>

#include <catch2/catch_test_macros.hpp>

namespace {

using fem::app::RecentFiles;

// An existing file `name` in `dir`, by its canonical path.
QString touch(const QTemporaryDir& dir, const QString& name)
{
    const QString path = dir.filePath(name);
    QFile file(path);
    REQUIRE(file.open(QIODevice::WriteOnly));
    file.close();
    return RecentFiles::normalized(path);
}

} // namespace

TEST_CASE("the recent files keep 10 at most, the last first", "[app][recent]")
{
    const QTemporaryDir dir;
    REQUIRE(dir.isValid());
    QSettings settings(dir.filePath(QStringLiteral("settings.ini")), QSettings::IniFormat);
    RecentFiles recent(&settings);
    CHECK(recent.paths().isEmpty());

    QStringList added;
    for (int k = 0; k < 12; ++k) {
        added.prepend(touch(dir, QStringLiteral("p%1.femapp").arg(k)));
        recent.add(added.front());
    }
    REQUIRE(recent.paths().size() == 10);
    CHECK(recent.paths() == added.mid(0, 10));

    // Kept between sessions: another object, another QSettings on the file.
    settings.sync();
    QSettings again(dir.filePath(QStringLiteral("settings.ini")), QSettings::IniFormat);
    CHECK(RecentFiles(&again).paths() == added.mid(0, 10));

    // A smaller size.
    RecentFiles three(&settings, 3);
    CHECK(three.paths() == added.mid(0, 3));
    three.add(added.at(5));
    CHECK(three.paths() == QStringList{added.at(5), added.at(0), added.at(1)});
}

TEST_CASE("the recent files have no repeats", "[app][recent]")
{
    const QTemporaryDir dir;
    REQUIRE(dir.isValid());
    QSettings settings(dir.filePath(QStringLiteral("settings.ini")), QSettings::IniFormat);
    RecentFiles recent(&settings);
    REQUIRE(QDir(dir.path()).mkdir(QStringLiteral("sub")));
    const QString a = touch(dir, QStringLiteral("a.femapp"));
    const QString b = touch(dir, QStringLiteral("sub/b.femapp.json"));

    recent.add(a);
    recent.add(b);
    // The same file again, by another spelling: back to the first place.
    recent.add(dir.filePath(QStringLiteral("sub/../a.femapp")));
    CHECK(recent.paths() == QStringList{a, b});
    recent.add(QDir(dir.path()).filePath(QStringLiteral("./sub/b.femapp.json")));
    CHECK(recent.paths() == QStringList{b, a});
#if defined(Q_OS_WIN)
    recent.add(a.toUpper());
    CHECK(recent.paths().size() == 2);
    CHECK(recent.paths().front().compare(a, Qt::CaseInsensitive) == 0);
#endif
    // Nothing for an empty path.
    recent.add(QString());
    CHECK(recent.paths().size() == 2);
}

TEST_CASE("a recent file gone is removed", "[app][recent]")
{
    const QTemporaryDir dir;
    REQUIRE(dir.isValid());
    QSettings settings(dir.filePath(QStringLiteral("settings.ini")), QSettings::IniFormat);
    RecentFiles recent(&settings);
    const QString a = touch(dir, QStringLiteral("a.femapp"));
    const QString b = touch(dir, QStringLiteral("b.femapp"));
    recent.add(a);
    recent.add(b);

    // Chosen from the menu and not found: removed by the path the menu had.
    REQUIRE(QFile::remove(a));
    recent.remove(a);
    CHECK(recent.paths() == QStringList{b});
    // Removing one not in the list changes nothing.
    recent.remove(dir.filePath(QStringLiteral("none.femapp")));
    CHECK(recent.paths() == QStringList{b});
    recent.remove(b);
    CHECK(recent.paths().isEmpty());
}
