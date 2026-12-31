#include "background_threads.hpp"
#include "cli_options.hpp"
#include "language.hpp"
#include "main_window.hpp"

#include <fem/core/version.hpp>

#include <QApplication>
#include <QCoreApplication>
#include <QFileInfo>
#include <QObject>
#include <QScopeGuard>
#include <QSettings>
#include <QString>
#include <QTimer>

#include <cstddef>
#include <cstdio>
#include <cstdlib>
#include <iostream>
#include <span>
#include <string_view>

namespace {

constexpr int kSmokeTestTimeoutMs = 10000;

int run(int argc, char** argv)
{
    const std::span<const char* const> args(argv, static_cast<std::size_t>(argc));
    const std::string_view version = fem::core::versionString();

    // Handled before QApplication exists so it works without a display.
    if (fem::app::parseCliOptions(args).showVersion) {
        std::cout << "femapp " << version << '\n';
        return EXIT_SUCCESS;
    }

    QApplication app(argc, argv);
    // REQ-014-10: where QSettings keeps the recent projects.
    QApplication::setOrganizationName(QStringLiteral("femapp"));
    QApplication::setApplicationName(QStringLiteral("femapp"));
    QApplication::setApplicationVersion(
        QString::fromUtf8(version.data(), static_cast<qsizetype>(version.size())));

    // REQ-041-01: the language chosen, not the one of the system.
    fem::app::applyLanguage(app, fem::app::savedLanguage(QSettings()));

    // REQ-014-11: the paths as the system gave them, every character kept.
    const fem::app::CliOptions options = fem::app::parseCliOptions(QCoreApplication::arguments());

    // After the window is gone and has asked its workers to stop.
    const auto workersEnd = qScopeGuard([] { fem::app::waitForWorkers(); });
    fem::app::MainWindow window;
    window.setQuietMessages(options.smokeTest);
    window.show();
    // REQ-014-14: the copies of a session that did not end normally first
    // (never in a smoke test, which nobody answers).
    const bool recovering = !options.smokeTest && window.offerRecovery();
    if (options.projectFile) {
        // REQ-014-11: a project wins over a mesh; after a recovered copy, it
        // asks to save it.
        const QString path = QFileInfo(*options.projectFile).absoluteFilePath();
        if (recovering) {
            auto* once = new QObject(&window); // NOLINT(cppcoreguidelines-owning-memory)
            const auto open = [&window, once, path] {
                once->deleteLater();
                QTimer::singleShot(0, &window, [&window, path] { window.openProject(path); });
            };
            QObject::connect(&window, &fem::app::MainWindow::projectOpened, once, open);
            QObject::connect(&window, &fem::app::MainWindow::projectFailed, once, open);
        } else {
            window.openProject(path);
        }
    } else if (options.meshFile) {
        // REQ-004-03
        window.importMesh(QString::fromStdString(*options.meshFile));
    }

    if (options.smokeTest) {
        // REQ-002-29: succeed once the viewport has rendered a frame, or once
        // the window has reported that no graphics backend is available
        // (REQ-002-06); fail if neither happens in time.
        const auto finish = [](const char* outcome) {
            static bool finished = false;
            if (!finished) {
                finished = true;
                std::cout << "femapp: smoke test: " << outcome << '\n' << std::flush;
                QApplication::exit(EXIT_SUCCESS);
            }
        };
        // REQ-014-11: with a project, wait until it is open.
        if (options.projectFile) {
            QObject::connect(&window, &fem::app::MainWindow::projectOpened, &window,
                             [finish] { finish("project opened"); });
            QObject::connect(&window, &fem::app::MainWindow::projectFailed, &window, [] {
                std::cout << "femapp: smoke test: project open failed\n" << std::flush;
                QApplication::exit(EXIT_FAILURE);
            });
        } else if (options.meshFile) {
            // REQ-004-31: with a mesh, wait until it is on screen.
            QObject::connect(&window, &fem::app::MainWindow::meshShown, &window,
                             [finish] { finish("mesh rendered"); });
            QObject::connect(&window, &fem::app::MainWindow::meshImportFailed, &window, [] {
                std::cout << "femapp: smoke test: mesh import failed\n" << std::flush;
                QApplication::exit(EXIT_FAILURE);
            });
        } else {
            QObject::connect(&window, &fem::app::MainWindow::viewportFrameRendered, &window,
                             [finish] { finish("frame rendered"); });
        }
        QObject::connect(&window, &fem::app::MainWindow::viewportUnavailable, &window,
                         [finish] { finish("viewport unavailable"); });
        if (!window.isViewportAvailable()) {
            QTimer::singleShot(0, &window, [finish] { finish("viewport unavailable"); });
        }
        QTimer::singleShot(kSmokeTestTimeoutMs, &window, [] {
            std::cout << "femapp: smoke test: timed out\n" << std::flush;
            QApplication::exit(EXIT_FAILURE);
        });
    }

    return QApplication::exec();
}

} // namespace

int main(int argc, char* argv[])
{
    try {
        return run(argc, argv);
    } catch (...) {
        std::fputs("femapp: fatal error\n", stderr);
        return EXIT_FAILURE;
    }
}
