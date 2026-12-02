#pragma once

// One QApplication for the whole test executable, on the offscreen platform,
// whatever test case comes first.

#include <QApplication>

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
        return std::make_unique<QApplication>(argc, argv.data());
    }();
}

} // namespace fem::app::test
