// Feature 014 (T20 to T23; design §5.7 to §5.9, §6): the File menu of the
// main window, its recent files, the drop of a project, the recovery copy
// and the export to VTU, on the offscreen platform, with the questions
// answered by the test (REQ-014-01, 05, 06, 10 to 18, 20; AC-5, AC-6, AC-8,
// AC-12).

#include "main_window.hpp"
#include "model_controller.hpp"
#include "project_session.hpp"
#include "recent_files.hpp"
#include "widgets_application.hpp"

#include <fem/geom/drawing.hpp>
#include <fem/io/project.hpp>

#include <QAction>
#include <QCoreApplication>
#include <QDir>
#include <QDropEvent>
#include <QEventLoop>
#include <QFile>
#include <QMenu>
#include <QMimeData>
#include <QSettings>
#include <QTemporaryDir>
#include <QTimer>
#include <QUrl>

#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <chrono>
#include <cstddef>
#include <deque>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <memory>
#include <optional>
#include <ranges>
#include <string>
#include <utility>

namespace {

using fem::app::MainWindow;
using fem::app::ModelController;
using fem::app::ProjectPrompts;
using fem::io::ProjectFormat;
using Answer = ProjectPrompts::Answer;
using Recover = ProjectPrompts::RecoveryAnswer;
using namespace std::chrono_literals;

// The answers the test gives, and what was asked.
struct Answers
{
    std::deque<Answer> save;                      // askToSave, in order
    QString open;                                 // openPath
    std::optional<ProjectPrompts::Target> target; // savePath
    int askedToSave = 0;
    int askedToOpen = 0;
    int askedWhere = 0;
    std::deque<ProjectPrompts::RecoveryAnswer> recover; // askToRecover, in order
    QStringList askedToRecover;                         // the originals
    QString exportTo;                                   // exportPath
    QString exportSuggested;                            // what it was given
};

class StubPrompts : public ProjectPrompts
{
public:
    explicit StubPrompts(Answers& answers)
        : m_answers(answers)
    {}

    Answer askToSave(QWidget* /*parent*/, const QString& /*name*/) override
    {
        ++m_answers.askedToSave;
        REQUIRE_FALSE(m_answers.save.empty());
        const Answer answer = m_answers.save.front();
        m_answers.save.pop_front();
        return answer;
    }
    RecoveryAnswer askToRecover(QWidget* /*parent*/, const QString& original,
                                const QDateTime& /*saved*/) override
    {
        m_answers.askedToRecover.append(original);
        REQUIRE_FALSE(m_answers.recover.empty());
        const RecoveryAnswer answer = m_answers.recover.front();
        m_answers.recover.pop_front();
        return answer;
    }
    QString exportPath(QWidget* /*parent*/, const QString& suggested) override
    {
        m_answers.exportSuggested = suggested;
        return m_answers.exportTo;
    }
    QString openPath(QWidget* /*parent*/) override
    {
        ++m_answers.askedToOpen;
        return m_answers.open;
    }
    std::optional<Target> savePath(QWidget* /*parent*/, const QString& /*suggested*/,
                                   ProjectFormat /*format*/) override
    {
        ++m_answers.askedWhere;
        return m_answers.target;
    }
    QString cadImportPath(QWidget* /*parent*/) override { return {}; }
    QString cadExportPath(QWidget* /*parent*/, const QString& /*suggested*/) override { return {}; }
    std::optional<bool> askExportSelection(QWidget* /*parent*/, int /*count*/) override
    {
        return std::nullopt;
    }

private:
    Answers& m_answers;
};

QString dataFile(const char* name)
{
    return QStringLiteral(FEMAPP_TEST_DATA_DIR "/project/") + QString::fromLatin1(name);
}

std::string bytesOf(const QString& path)
{
    std::ifstream in(std::filesystem::path(path.toStdU16String()), std::ios::binary);
    return {std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>()};
}

// A window whose questions the test answers.
struct Window
{
    Answers answers;
    QTemporaryDir recoveryDir; // never the user's
    std::unique_ptr<MainWindow> window;

    Window()
    {
        fem::app::test::ensureWidgetsApplication();
        qputenv("FEM_RHI_BACKEND", "null");
        window = std::make_unique<MainWindow>();
        window->setQuietMessages(true);
        window->setProjectPrompts(std::make_unique<StubPrompts>(answers));
        REQUIRE(recoveryDir.isValid());
        window->setRecoveryFolder(recoveryDir.filePath(QStringLiteral("recovery")));
    }

    // Waits (at most 60 s) for an export: "exported", "failed" or "".
    [[nodiscard]] std::string waitForExport(QStringList* warnings = nullptr) const
    {
        std::string outcome;
        QEventLoop loop;
        QObject::connect(window.get(), &MainWindow::vtuExported, &loop,
                         [&](const QString& /*path*/, const QStringList& told) {
                             outcome = "exported";
                             if (warnings != nullptr) {
                                 *warnings = told;
                             }
                             loop.quit();
                         });
        QObject::connect(window.get(), &MainWindow::projectFailed, &loop, [&] {
            outcome = "failed";
            loop.quit();
        });
        QTimer::singleShot(60000, &loop, &QEventLoop::quit);
        loop.exec();
        return outcome;
    }

    // Waits (at most `wait`) for a recovery copy; whether one was written.
    [[nodiscard]] bool waitForAutosave(std::chrono::milliseconds wait = 10s) const
    {
        bool written = false;
        QEventLoop loop;
        QObject::connect(window.get(), &MainWindow::autosaved, &loop, [&] {
            written = true;
            loop.quit();
        });
        QTimer::singleShot(wait, &loop, &QEventLoop::quit);
        loop.exec();
        return written;
    }

    [[nodiscard]] const fem::app::ProjectSession& session() const
    {
        return window->projectSession();
    }
    [[nodiscard]] const ModelController& model() const
    {
        const auto* model = window->findChild<ModelController*>();
        REQUIRE(model != nullptr);
        return *model;
    }
    [[nodiscard]] QAction* action(const QString& text) const
    {
        QAction* found = nullptr;
        for (QAction* a : window->findChildren<QAction*>()) {
            if (a->text() == text) {
                found = a;
            }
        }
        INFO("the action " << text.toStdString());
        REQUIRE(found != nullptr);
        return found;
    }
    // A display option changed by the user: a change of the project.
    void change() const { action(QStringLiteral("&Grid"))->trigger(); }

    // Waits (at most 60 s) for the jobs of the project to end; the last
    // outcome: "opened", "saved", "failed" or "" (nothing ran).
    [[nodiscard]] std::string waitForJobs() const
    {
        std::string outcome;
        while (window->isProjectBusy()) {
            QEventLoop loop;
            QObject::connect(window.get(), &MainWindow::projectOpened, &loop, [&] {
                outcome = "opened";
                loop.quit();
            });
            QObject::connect(window.get(), &MainWindow::projectSaved, &loop, [&] {
                outcome = "saved";
                loop.quit();
            });
            QObject::connect(window.get(), &MainWindow::projectFailed, &loop, [&] {
                outcome = "failed";
                loop.quit();
            });
            QTimer::singleShot(60000, &loop, &QEventLoop::quit);
            loop.exec();
        }
        return outcome;
    }
};

// The recent files of the window's submenu, as kept.
QStringList recentPaths(const MainWindow& window)
{
    const auto* menu = window.findChild<QMenu*>(QStringLiteral("recentMenu"));
    REQUIRE(menu != nullptr);
    QStringList paths;
    for (const QAction* action : menu->actions()) {
        paths.append(QDir::fromNativeSeparators(action->statusTip()));
    }
    return paths;
}

QAction* recentAction(const MainWindow& window, qsizetype index)
{
    const auto* menu = window.findChild<QMenu*>(QStringLiteral("recentMenu"));
    REQUIRE(menu != nullptr);
    REQUIRE(index < menu->actions().size());
    return menu->actions().at(index);
}

// No recent files from an earlier test case.
void clearRecentFiles()
{
    fem::app::test::ensureWidgetsApplication();
    QSettings().remove(QStringLiteral("project/recentFiles"));
}

// Drops `path` on the window, as a file from the desktop; whether the
// window took it.
[[nodiscard]] bool dropFile(MainWindow& window, const QString& path)
{
    QMimeData data;
    data.setUrls({QUrl::fromLocalFile(path)});
    QDragEnterEvent enter(QPoint(10, 10), Qt::CopyAction, &data, Qt::LeftButton, Qt::NoModifier);
    QCoreApplication::sendEvent(&window, &enter);
    QDropEvent event(QPointF(10, 10), Qt::CopyAction, &data, Qt::LeftButton, Qt::NoModifier);
    QCoreApplication::sendEvent(&window, &event);
    return enter.isAccepted() && event.isAccepted();
}

// A copy of the frame of 013 in `dir`, to save over.
QString frameCopy(const QTemporaryDir& dir, const char* name = "frame.femapp")
{
    const QString path = dir.filePath(QString::fromLatin1(name));
    REQUIRE(QFile::copy(dataFile("frame_v1.femapp"), path));
    QFile(path).setPermissions(QFile::ReadOwner | QFile::WriteOwner);
    return path;
}

} // namespace

TEST_CASE("the window opens a project with its file, format and title", "[app][project][window]")
{
    const QTemporaryDir dir;
    REQUIRE(dir.isValid());
    Window w;
    CHECK(w.window->windowTitle() == QStringLiteral("Untitled[*] \u2014 femapp"));
    CHECK_FALSE(w.session().isModified());

    const QString path = frameCopy(dir);
    w.window->openProject(path);
    CHECK(w.window->isProjectBusy());
    CHECK(w.waitForJobs() == "opened");
    CHECK(w.session().path() == path);
    CHECK(w.session().format() == ProjectFormat::Binary);
    CHECK_FALSE(w.session().isModified());
    CHECK(w.window->windowTitle() == QStringLiteral("frame.femapp[*] \u2014 femapp"));
    CHECK_FALSE(w.window->isWindowModified());

    const auto project = fem::io::loadProject(std::filesystem::path(path.toStdU16String()));
    REQUIRE(project.has_value());
    CHECK(w.model().document().items().size() == project->project.document.items().size());
    CHECK(w.model().results().all().size() == project->project.results.size());
    REQUIRE(w.model().mesh().mesh != nullptr);
    // A display option marks it; the title shows it.
    w.change();
    CHECK(w.session().isModified());
    CHECK(w.window->isWindowModified());
    // An open text project is Text.
    w.answers.save = {Answer::Discard};
    w.window->openProject(dataFile("frame_v1.femapp.json"));
    CHECK(w.waitForJobs() == "opened");
    CHECK(w.session().format() == ProjectFormat::Text);
}

TEST_CASE("a project of version 2 opens with its layers", "[app][project][window]")
{
    // REQ-016-35: the curves, the layers, the current layer and the colors.
    const Window w;
    w.window->openProject(dataFile("frame_v2.femapp"));
    REQUIRE(w.waitForJobs() == "opened");
    const auto saved =
        fem::io::loadProject(std::filesystem::path(dataFile("frame_v2.femapp").toStdU16String()));
    REQUIRE(saved.has_value());
    const fem::geom::Drawing& expected = saved->project.drawing;
    const fem::geom::Drawing& drawing = w.model().drawing();
    const auto sameEntity = [](const fem::geom::Entity& a, const fem::geom::Entity& b) {
        return a.id == b.id && a.layer == b.layer && a.color == b.color &&
               a.shape.index() == b.shape.index();
    };
    CHECK(std::ranges::equal(drawing.entities(), expected.entities(), sameEntity));
    CHECK(std::ranges::equal(drawing.layers(), expected.layers()));
    CHECK(drawing.layers().size() == 4);
    CHECK(drawing.currentLayer() == expected.currentLayer());
    const fem::geom::Layer* current = drawing.findLayer(drawing.currentLayer());
    REQUIRE(current != nullptr);
    CHECK(current->name == "Curves");
    CHECK(drawing.lastId() == expected.lastId());
}

TEST_CASE("Cancel keeps everything as it was", "[app][project][window]")
{
    const QTemporaryDir dir;
    REQUIRE(dir.isValid());
    Window w;
    const QString path = frameCopy(dir);
    w.window->openProject(path);
    REQUIRE(w.waitForJobs() == "opened");
    const std::size_t items = w.model().document().items().size();
    w.change();
    REQUIRE(w.session().isModified());

    w.answers.save = {Answer::Cancel, Answer::Cancel, Answer::Cancel, Answer::Cancel};
    w.window->newProject();
    w.window->chooseProject();
    w.window->openProject(dataFile("frame_v1.femapp.json"));
    CHECK(w.waitForJobs().empty());
    CHECK(w.answers.askedToSave == 3);
    CHECK(w.answers.askedToOpen == 0);
    CHECK(w.session().path() == path);
    CHECK(w.session().isModified());
    CHECK(w.model().document().items().size() == items);

    // Closing the window too.
    w.window->show();
    CHECK_FALSE(w.window->close());
    CHECK(w.window->isVisible());
    CHECK(w.answers.askedToSave == 4);
    CHECK(w.session().isModified());
}

TEST_CASE("Discard goes on, and Save saves first", "[app][project][window]")
{
    const QTemporaryDir dir;
    REQUIRE(dir.isValid());
    Window w;
    const QString path = frameCopy(dir);
    w.window->openProject(path);
    REQUIRE(w.waitForJobs() == "opened");

    SECTION("Discard: the other project opens, this one is not saved")
    {
        w.change();
        const std::string before = bytesOf(path);
        w.answers.save = {Answer::Discard};
        w.window->openProject(dataFile("frame_v1.femapp.json"));
        CHECK(w.waitForJobs() == "opened");
        CHECK(w.session().path() == dataFile("frame_v1.femapp.json"));
        CHECK_FALSE(w.session().isModified());
        CHECK(bytesOf(path) == before);
    }

    SECTION("Save: saved, then the other project opens")
    {
        w.change();
        int saved = 0;
        QObject::connect(w.window.get(), &MainWindow::projectSaved,
                         [&saved](const QString&) { ++saved; });
        w.answers.save = {Answer::Save};
        w.answers.open = dataFile("frame_v1.femapp.json");
        w.window->chooseProject();
        CHECK(w.waitForJobs() == "opened");
        CHECK(saved == 1);
        CHECK(w.answers.askedToOpen == 1);
        CHECK(w.session().path() == dataFile("frame_v1.femapp.json"));
        // The view saved has the grid as changed.
        const auto reread = fem::io::loadProject(std::filesystem::path(path.toStdU16String()));
        REQUIRE(reread.has_value());
        CHECK(fem::app::viewStateFrom(reread->project.view).grid);
    }

    SECTION("New, after Discard: an empty Untitled project")
    {
        w.change();
        w.answers.save = {Answer::Discard};
        w.window->newProject();
        CHECK(w.waitForJobs().empty());
        CHECK(w.session().path().isEmpty());
        CHECK_FALSE(w.session().isModified());
        CHECK(w.model().document().items().empty());
        CHECK(w.model().results().all().empty());
        CHECK(w.model().mesh().mesh == nullptr);
        CHECK(w.window->windowTitle() == QStringLiteral("Untitled[*] \u2014 femapp"));
    }

    SECTION("Closing with Save: saved, then closed")
    {
        w.window->show();
        w.change();
        w.answers.save = {Answer::Save};
        CHECK_FALSE(w.window->close()); // closed once saved
        CHECK(w.waitForJobs() == "saved");
        QEventLoop loop;
        QTimer::singleShot(50, &loop, &QEventLoop::quit);
        loop.exec();
        CHECK_FALSE(w.window->isVisible());
        CHECK_FALSE(w.session().isModified());
    }
}

TEST_CASE("Save As writes the format of its filter, and Save keeps it", "[app][project][window]")
{
    const QTemporaryDir dir;
    REQUIRE(dir.isValid());
    Window w;

    // An Untitled project is saved through Save As.
    const QString first = dir.filePath(QStringLiteral("first.femapp"));
    w.answers.target = ProjectPrompts::Target{.path = first, .format = ProjectFormat::Binary};
    w.window->saveProject();
    CHECK(w.answers.askedWhere == 1);
    CHECK(w.waitForJobs() == "saved");
    CHECK(fem::io::projectFormatOf(bytesOf(first)) == ProjectFormat::Binary);

    w.window->openProject(frameCopy(dir));
    REQUIRE(w.waitForJobs() == "opened");
    const QString text = dir.filePath(QStringLiteral("frame.femapp.json"));
    w.answers.target = ProjectPrompts::Target{.path = text, .format = ProjectFormat::Text};
    w.window->saveProjectAs();
    CHECK(w.waitForJobs() == "saved");
    CHECK(fem::io::projectFormatOf(bytesOf(text)) == ProjectFormat::Text);
    CHECK(w.session().path() == text);
    CHECK(w.session().format() == ProjectFormat::Text);
    CHECK(w.window->windowTitle() == QStringLiteral("frame.femapp.json[*] \u2014 femapp"));

    // Save, after a change: still text, without asking where (AC-12).
    w.change();
    REQUIRE(w.session().isModified());
    w.window->saveProject();
    CHECK(w.waitForJobs() == "saved");
    CHECK(w.answers.askedWhere == 2);
    CHECK_FALSE(w.session().isModified());
    CHECK(fem::io::projectFormatOf(bytesOf(text)) == ProjectFormat::Text);
    CHECK(fem::app::viewStateFrom(
              fem::io::loadProject(std::filesystem::path(text.toStdU16String()))->project.view)
              .grid);

    // Save As cancelled: nothing.
    w.answers.target.reset();
    w.window->saveProjectAs();
    CHECK(w.waitForJobs().empty());
    CHECK(w.session().path() == text);
}

TEST_CASE("opening restores the project and its view", "[app][project][window]")
{
    const QTemporaryDir dir;
    REQUIRE(dir.isValid());
    Window w;
    w.window->openProject(frameCopy(dir));
    REQUIRE(w.waitForJobs() == "opened");
    const std::size_t items = w.model().document().items().size();
    const std::size_t results = w.model().results().all().size();
    REQUIRE(results > 0);

    // A view away from the defaults, with the last result chosen.
    fem::app::ViewState view = w.window->viewState();
    view.yaw = 0.7;
    view.pitch = -0.3;
    view.distance = 42.0;
    view.projection = fem::render::Projection::Perspective;
    view.display = fem::render::DisplayMode::Wireframe;
    view.color = fem::render::ColorMode::ByGroup;
    view.grid = true;
    view.axes = false;
    view.result = (*std::prev(w.model().results().all().end())).item;
    view.mode = 0;
    view.settings.bands = 7;
    w.window->applyViewState(view);
    const fem::app::ViewState applied = w.window->viewState();
    CHECK(applied.result == view.result);

    const QString saved = dir.filePath(QStringLiteral("viewed.femapp"));
    w.answers.target = ProjectPrompts::Target{.path = saved, .format = ProjectFormat::Binary};
    w.window->saveProjectAs();
    REQUIRE(w.waitForJobs() == "saved");

    // Into another window.
    const Window other;
    other.window->openProject(saved);
    REQUIRE(other.waitForJobs() == "opened");
    CHECK(other.model().document().items().size() == items);
    CHECK(other.model().results().all().size() == results);
    const fem::app::ViewState back = other.window->viewState();
    CHECK(back.yaw == applied.yaw);
    CHECK(back.pitch == applied.pitch);
    CHECK(back.distance == applied.distance);
    CHECK(back.target == applied.target);
    CHECK(back.projection == fem::render::Projection::Perspective);
    CHECK(back.display == fem::render::DisplayMode::Wireframe);
    CHECK(back.color == fem::render::ColorMode::ByGroup);
    CHECK(back.grid);
    CHECK_FALSE(back.axes);
    CHECK(back.result == applied.result);
    CHECK(back.settings.bands == 7);
    // The menu of the View shows it.
    CHECK(other.action(QStringLiteral("&Grid"))->isChecked());
    CHECK_FALSE(other.session().isModified());
}

TEST_CASE("the edits wait while a project is opened", "[app][project][window]")
{
    const QTemporaryDir dir;
    REQUIRE(dir.isValid());
    const Window w;
    QAction* newAction = w.action(QStringLiteral("&New"));
    QAction* exitAction = w.action(QStringLiteral("E&xit"));
    QAction* grid = w.action(QStringLiteral("&Grid"));
    REQUIRE(newAction->isEnabled());
    const bool gridEnabled = grid->isEnabled();

    w.window->openProject(frameCopy(dir));
    REQUIRE(w.window->isProjectBusy());
    CHECK_FALSE(newAction->isEnabled());
    CHECK_FALSE(grid->isEnabled());
    CHECK(exitAction->isEnabled());
    CHECK_FALSE(w.window->centralWidget()->isEnabled());
    // A second one is not started.
    w.window->openProject(dataFile("frame_v1.femapp.json"));
    CHECK(w.waitForJobs() == "opened");
    CHECK(w.session().path() != dataFile("frame_v1.femapp.json"));

    CHECK(newAction->isEnabled());
    CHECK(grid->isEnabled() == gridEnabled);
    CHECK(w.window->centralWidget()->isEnabled());

    // A file that cannot be read: a message, and the project stays.
    const QString path = w.session().path();
    w.window->openProject(dir.filePath(QStringLiteral("none.femapp")));
    CHECK(w.waitForJobs() == "failed");
    CHECK(w.session().path() == path);
    CHECK(newAction->isEnabled());
}

TEST_CASE("the extension follows the format", "[app][project][window]")
{
    using fem::app::projectPathFor;
    const QString dir = QStringLiteral("C:/work/");
    CHECK(projectPathFor(dir + "frame", ProjectFormat::Binary) == dir + "frame.femapp");
    CHECK(projectPathFor(dir + "frame", ProjectFormat::Text) == dir + "frame.femapp.json");
    CHECK(projectPathFor(dir + "frame.femapp", ProjectFormat::Text) == dir + "frame.femapp.json");
    CHECK(projectPathFor(dir + "frame.femapp.json", ProjectFormat::Binary) == dir + "frame.femapp");
    CHECK(projectPathFor(dir + "Frame.FEMAPP", ProjectFormat::Binary) == dir + "Frame.FEMAPP");
    CHECK(projectPathFor(dir + "frame.json", ProjectFormat::Text) ==
          dir + "frame.json.femapp.json");
}

TEST_CASE("the recent files are the projects opened and saved", "[app][project][window][recent]")
{
    using fem::app::RecentFiles;
    const QTemporaryDir dir;
    REQUIRE(dir.isValid());
    clearRecentFiles();
    Window w;
    const auto* menu = w.window->findChild<QMenu*>(QStringLiteral("recentMenu"));
    REQUIRE(menu != nullptr);
    CHECK(recentPaths(*w.window).isEmpty());
    CHECK_FALSE(menu->menuAction()->isEnabled());

    // Opened, then saved as another: the last first.
    const QString first = frameCopy(dir);
    w.window->openProject(first);
    REQUIRE(w.waitForJobs() == "opened");
    const QString second = dir.filePath(QStringLiteral("other.femapp.json"));
    w.answers.target = ProjectPrompts::Target{.path = second, .format = ProjectFormat::Text};
    w.window->saveProjectAs();
    REQUIRE(w.waitForJobs() == "saved");
    CHECK(recentPaths(*w.window) ==
          QStringList{RecentFiles::normalized(second), RecentFiles::normalized(first)});
    CHECK(menu->menuAction()->isEnabled());
    CHECK(recentAction(*w.window, 0)->text() == QStringLiteral("&1 other.femapp.json"));
    CHECK(recentAction(*w.window, 1)->text() == QStringLiteral("&2 frame.femapp"));

    // Chosen: it opens, and comes first.
    recentAction(*w.window, 1)->trigger();
    CHECK(w.waitForJobs() == "opened");
    CHECK(w.session().format() == ProjectFormat::Binary);
    CHECK(recentPaths(*w.window).first() == RecentFiles::normalized(first));

    // Kept for the next session.
    {
        const Window again;
        CHECK(recentPaths(*again.window) == recentPaths(*w.window));
    }

    // A file gone: told, out of the list, and nothing opened or asked.
    w.change();
    REQUIRE(QFile::remove(second));
    recentAction(*w.window, 1)->trigger();
    CHECK(w.waitForJobs().empty());
    CHECK(w.answers.askedToSave == 0);
    CHECK(recentPaths(*w.window) == QStringList{RecentFiles::normalized(first)});
    CHECK(w.session().path() == first);
    CHECK(w.session().isModified());
}

TEST_CASE("a project dropped on the window is opened", "[app][project][window]")
{
    const QTemporaryDir dir;
    REQUIRE(dir.isValid());
    clearRecentFiles();
    Window w;

    const QString binary = frameCopy(dir, "Dropped.FEMAPP");
    CHECK(dropFile(*w.window, binary));
    CHECK(w.waitForJobs() == "opened");
    CHECK(w.session().path() == binary);
    CHECK(w.session().format() == ProjectFormat::Binary);

    // With changes, the question first; the format comes from the content.
    w.change();
    w.answers.save = {Answer::Discard};
    CHECK(dropFile(*w.window, dataFile("frame_v1.femapp.json")));
    CHECK(w.waitForJobs() == "opened");
    CHECK(w.answers.askedToSave == 1);
    CHECK(w.session().format() == ProjectFormat::Text);

    // Another kind of file does nothing.
    const QString notes = dir.filePath(QStringLiteral("notes.txt"));
    CHECK_FALSE(dropFile(*w.window, notes));
    CHECK(w.waitForJobs().empty());
    CHECK(w.session().path() == dataFile("frame_v1.femapp.json"));
}

TEST_CASE("the recovery copy is written with changes and goes when saved or closed",
          "[app][project][window][recovery]")
{
    const QTemporaryDir dir;
    REQUIRE(dir.isValid());
    clearRecentFiles();
    Window w;
    const QString path = frameCopy(dir);
    w.window->openProject(path);
    REQUIRE(w.waitForJobs() == "opened");
    fem::app::Recovery& recovery = w.window->recovery();
    const QString copy = recovery.path();
    recovery.setInterval(50ms);

    // No changes, no copy.
    CHECK_FALSE(w.waitForAutosave(300ms));
    CHECK_FALSE(QFile::exists(copy));

    // With changes: a binary copy, and the file of the user untouched.
    const std::string before = bytesOf(path);
    w.change();
    REQUIRE(w.waitForAutosave());
    REQUIRE(QFile::exists(copy));
    CHECK(fem::io::projectFormatOf(bytesOf(copy)) == ProjectFormat::Binary);
    CHECK(bytesOf(path) == before);
    CHECK(w.session().isModified());

    // Saved: gone, and no new one while nothing changes.
    recovery.setInterval(0ms);
    w.window->saveProject();
    REQUIRE(w.waitForJobs() == "saved");
    CHECK_FALSE(QFile::exists(copy));
    recovery.setInterval(50ms);
    CHECK_FALSE(w.waitForAutosave(300ms));

    // Closed, the changes discarded: gone.
    w.change();
    REQUIRE(w.waitForAutosave());
    REQUIRE(QFile::exists(copy));
    recovery.setInterval(0ms);
    w.window->show();
    w.answers.save = {Answer::Discard};
    CHECK(w.window->close());
    CHECK_FALSE(QFile::exists(copy));
    CHECK(recovery.orphans().empty());
}

TEST_CASE("a copy left by a session that died is offered", "[app][project][window][recovery]")
{
    const QTemporaryDir dir;
    REQUIRE(dir.isValid());
    clearRecentFiles();
    Window w;
    const QString folder = w.window->recovery().folder();
    REQUIRE(QDir().mkpath(folder));

    // The original is a text project; the copy, binary.
    const QString original = dir.filePath(QStringLiteral("frame.femapp.json"));
    REQUIRE(QFile::copy(dataFile("frame_v1.femapp.json"), original));
    QFile(original).setPermissions(QFile::ReadOwner | QFile::WriteOwner);
    const QString copy = folder + QStringLiteral("/dead.femapp");
    REQUIRE(QFile::copy(dataFile("frame_v1.femapp"), copy));
    {
        QFile side(folder + QStringLiteral("/dead.json"));
        REQUIRE(side.open(QIODevice::WriteOnly));
        side.write(QStringLiteral("{\"original\": \"%1\", \"saved\": \"2026-05-06T07:08:09Z\"}")
                       .arg(original)
                       .toUtf8());
    }

    // Recovered: with changes, bound to the original, in its format.
    w.answers.recover = {Recover::Recover};
    CHECK(w.window->offerRecovery());
    CHECK(w.answers.askedToRecover == QStringList{original});
    CHECK(w.waitForJobs() == "opened");
    CHECK(w.session().path() == original);
    CHECK(w.session().format() == ProjectFormat::Text);
    CHECK(w.session().isModified());
    CHECK(w.window->windowTitle() == QStringLiteral("frame.femapp.json[*] \u2014 femapp"));
    CHECK(w.window->isWindowModified());
    CHECK(w.model().mesh().mesh != nullptr);
    // Not a recent file: the copy is nobody's.
    CHECK(recentPaths(*w.window).isEmpty());
    // Kept until saved; then the original is written, in text.
    CHECK(QFile::exists(copy));
    w.window->saveProject();
    REQUIRE(w.waitForJobs() == "saved");
    CHECK_FALSE(QFile::exists(copy));
    CHECK(fem::io::projectFormatOf(bytesOf(original)) == ProjectFormat::Text);
    CHECK_FALSE(w.session().isModified());

    // Discarded: gone at once, and nothing opened.
    const QString other = folder + QStringLiteral("/other.femapp");
    REQUIRE(QFile::copy(dataFile("frame_v1.femapp"), other));
    w.answers.recover = {Recover::Discard};
    CHECK_FALSE(w.window->offerRecovery());
    CHECK(w.answers.askedToRecover.size() == 2);
    CHECK(w.answers.askedToRecover.back().isEmpty());
    CHECK(w.waitForJobs().empty());
    CHECK_FALSE(QFile::exists(other));
    CHECK(w.session().path() == original);
    // None left.
    CHECK_FALSE(w.window->offerRecovery());
}

TEST_CASE("the frame and its results are exported to VTU", "[app][project][window][vtu]")
{
    const QTemporaryDir dir;
    REQUIRE(dir.isValid());
    clearRecentFiles();
    Window w;
    // Nothing to export yet: told, and nothing asked.
    w.window->exportVtu();
    CHECK(w.answers.exportSuggested.isEmpty());

    const QString path = frameCopy(dir);
    w.window->openProject(path);
    REQUIRE(w.waitForJobs() == "opened");
    const std::size_t results = std::ranges::distance(w.model().results().all());
    REQUIRE(results > 0);

    // Cancelled: nothing.
    w.window->exportVtu();
    CHECK(w.answers.exportSuggested == dir.filePath(QStringLiteral("frame.vtu")));
    CHECK(QDir(dir.path()).entryList({QStringLiteral("*.vtu")}).isEmpty());

    // The extension is added; one .vtu per result and mode, and the .pvd.
    const QDir out(dir.filePath(QStringLiteral("out")));
    REQUIRE(QDir().mkpath(out.path()));
    w.answers.exportTo = out.filePath(QStringLiteral("frame"));
    QStringList warnings{QStringLiteral("not told")};
    w.window->exportVtu();
    REQUIRE(w.waitForExport(&warnings) == "exported");
    CHECK(warnings.isEmpty());
    const QStringList vtus = out.entryList({QStringLiteral("*.vtu")}, QDir::Files, QDir::Name);
    CHECK(static_cast<std::size_t>(vtus.size()) >= results);
    CHECK(vtus.first() == QStringLiteral("frame_0.vtu"));
    REQUIRE(QFile::exists(out.filePath(QStringLiteral("frame.pvd"))));
    const std::string pvd = bytesOf(out.filePath(QStringLiteral("frame.pvd")));
    std::size_t dataSets = 0;
    for (std::size_t at = pvd.find("<DataSet"); at != std::string::npos;
         at = pvd.find("<DataSet", at + 1)) {
        ++dataSets;
    }
    CHECK(dataSets == static_cast<std::size_t>(vtus.size()));
    CHECK(out.entryList({QStringLiteral("*.tmp")}, QDir::Files).isEmpty());
    // The edits went on: the project is as it was.
    CHECK_FALSE(w.session().isModified());

    // A folder that does not exist: told, and no file.
    const QString nowhere = dir.filePath(QStringLiteral("none/frame.vtu"));
    w.answers.exportTo = nowhere;
    w.window->exportVtu();
    CHECK(w.waitForExport() == "failed");
    CHECK_FALSE(QFile::exists(nowhere));
    CHECK_FALSE(QDir(dir.filePath(QStringLiteral("none"))).exists());
}
