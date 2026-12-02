#pragma once

// One QApplication for the whole test executable, on the offscreen platform,
// whatever test case comes first. Its QSettings are an INI file in a
// temporary folder, never the user's.

#include <QApplication>
#include <QSettings>
#include <QTemporaryDir>

#include <array>
#include <memory>

namespace fem::app::test {

inline void ensureWidgetsApplication()
{
    static int argc = 1;
    static std::array<char, 18> name = {"test_app_widgets"};
    static std::array<char*, 2> argv = {name.data(), nullptr};
    static const std::unique_ptr<QApplication> app = [] {
        qputenv("QT_QPA_PLATFORM", "offscreen");
        auto made = std::make_unique<QApplication>(argc, argv.data());
        QCoreApplication::setOrganizationName(QStringLiteral("femapp-tests"));
        QCoreApplication::setApplicationName(QStringLiteral("test_app_widgets"));
        return made;
    }();
    static const QTemporaryDir settings;
    static const bool isolated = [] {
        QSettings::setDefaultFormat(QSettings::IniFormat);
        QSettings::setPath(QSettings::IniFormat, QSettings::UserScope, settings.path());
        return true;
    }();
    (void)isolated;
}

} // namespace fem::app::test
