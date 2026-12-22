// Feature 020 (T23 to T26; design §5.7, §5.8, §6): the CAD import and
// export in the app, on the offscreen platform, with the questions answered
// by the test (REQ-020-01 to 07, 21, 25, 27, 28).

#include "cad_job.hpp"
#include "cad_text.hpp"
#include "drafting_controller.hpp"
#include "frame_document.hpp"
#include "main_window.hpp"
#include "model_controller.hpp"
#include "widgets_application.hpp"

#include <fem/geom/cad_exchange.hpp>
#include <fem/geom/drawing.hpp>
#include <fem/io/dxf.hpp>
#include <fem/io/project.hpp>
#include <fem/render/viewport.hpp>
#include <fem/setup/units.hpp>

#include <QAction>
#include <QEventLoop>
#include <QFile>
#include <QTemporaryDir>
#include <QThread>
#include <QTimer>
#include <QUndoStack>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cstddef>
#include <filesystem>
#include <fstream>
#include <memory>
#include <optional>
#include <ranges>
#include <string>
#include <variant>
#include <vector>

namespace {

namespace geom = fem::geom;
using fem::app::CadJob;
using fem::app::DraftingController;
using fem::app::MainWindow;
using fem::app::ModelController;
using fem::app::ProjectPrompts;

struct Answers
{
    QString importPath;
    QString exportPath;
    QString exportSuggested;
    std::optional<bool> selection;
    int askedSelection = 0;
};

class CadPrompts : public ProjectPrompts
{
public:
    explicit CadPrompts(Answers& answers)
        : m_answers(answers)
    {}
    Answer askToSave(QWidget* /*parent*/, const QString& /*name*/) override
    {
        return Answer::Discard;
    }
    RecoveryAnswer askToRecover(QWidget* /*parent*/, const QString& /*original*/,
                                const QDateTime& /*saved*/) override
    {
        return RecoveryAnswer::Discard;
    }
    QString exportPath(QWidget* /*parent*/, const QString& /*suggested*/) override { return {}; }
    QString openPath(QWidget* /*parent*/) override { return {}; }
    std::optional<Target> savePath(QWidget* /*parent*/, const QString& /*suggested*/,
                                   fem::io::ProjectFormat /*format*/) override
    {
        return std::nullopt;
    }
    QString cadImportPath(QWidget* /*parent*/) override { return m_answers.importPath; }
    QString cadExportPath(QWidget* /*parent*/, const QString& suggested) override
    {
        m_answers.exportSuggested = suggested;
        return m_answers.exportPath;
    }
    std::optional<bool> askExportSelection(QWidget* /*parent*/, int /*count*/) override
    {
        ++m_answers.askedSelection;
        return m_answers.selection;
    }

private:
    Answers& m_answers;
};

QString fixture(const char* name)
{
    return QStringLiteral(FEMAPP_CAD_FIXTURES_DIR "/") + QString::fromLatin1(name);
}

QString dxfFile(const char* name)
{
    return QStringLiteral(FEMAPP_TEST_DATA_DIR "/dxf/") + QString::fromLatin1(name);
}

struct Outcome
{
    std::string kind; // "imported", "exported", "failed" or "" (timed out)
    int added = 0;
    QStringList lines;
    QString message;
};

struct Window
{
    Answers answers;
    QTemporaryDir folder;
    std::unique_ptr<MainWindow> window;
    DraftingController* drafting = nullptr;
    ModelController* model = nullptr;
    fem::render::Viewport* viewport = nullptr;

    Window()
    {
        fem::app::test::ensureWidgetsApplication();
        qputenv("FEM_RHI_BACKEND", "null");
        window = std::make_unique<MainWindow>();
        window->setQuietMessages(true);
        window->setProjectPrompts(std::make_unique<CadPrompts>(answers));
        REQUIRE(folder.isValid());
        window->setRecoveryFolder(folder.filePath(QStringLiteral("recovery")));
        drafting = window->findChild<DraftingController*>();
        model = window->findChild<ModelController*>();
        viewport = window->findChild<fem::render::Viewport*>();
        REQUIRE(drafting != nullptr);
        REQUIRE(model != nullptr);
        REQUIRE(viewport != nullptr);
    }

    [[nodiscard]] Outcome wait() const
    {
        Outcome out;
        QEventLoop loop;
        QObject::connect(window.get(), &MainWindow::cadImported, &loop,
                         [&](const QString&, int added, const QStringList& lines) {
                             out = {
                                 .kind = "imported", .added = added, .lines = lines, .message = {}};
                             loop.quit();
                         });
        QObject::connect(window.get(), &MainWindow::cadExported, &loop,
                         [&](const QString&, const QStringList& lines) {
                             out = {.kind = "exported", .added = 0, .lines = lines, .message = {}};
                             loop.quit();
                         });
        QObject::connect(window.get(), &MainWindow::cadFailed, &loop,
                         [&](const QString&, const QString& message) {
                             out = {.kind = "failed", .added = 0, .lines = {}, .message = message};
                             loop.quit();
                         });
        QTimer::singleShot(60000, &loop, &QEventLoop::quit);
        loop.exec();
        return out;
    }

    [[nodiscard]] QAction* action(const QString& text) const
    {
        QAction* found = nullptr;
        for (QAction* a : window->findChildren<QAction*>()) {
            if (a->text() == text) {
                found = a;
                break;
            }
        }
        INFO("no action " << text.toStdString());
        REQUIRE(found != nullptr);
        return found;
    }

    [[nodiscard]] const geom::Drawing& drawing() const { return drafting->drawing(); }
};

template <typename T>
std::size_t countOf(const geom::Drawing& drawing)
{
    return static_cast<std::size_t>(
        std::ranges::count_if(drawing.entities(), [](const geom::Entity& e) {
            return std::holds_alternative<T>(e.shape);
        }));
}

} // namespace

TEST_CASE("the words of the CAD import and export", "[app][cad]")
{
    fem::app::test::ensureWidgetsApplication();
    geom::CadReport report;
    report.entities[9] = 3;
    report.entities[1] = 1;
    report.repaired = 1;
    report.exploded = 2;
    report.skip("MTEXT", geom::CadSkip::Unsupported, 4);
    report.skip("solid", geom::CadSkip::Invalid, 1, "bracket");
    report.fileUnit = 1e-3;
    const QStringList lines = fem::app::cadReportLines(report, true);
    REQUIRE(lines.size() == 6);
    CHECK(lines[0].contains(QStringLiteral("3 solid(s)")));
    CHECK(lines[0].contains(QStringLiteral("1 line(s)")));
    CHECK(lines[3].contains(QStringLiteral("MTEXT")));
    CHECK(lines[4].contains(QStringLiteral("bracket")));
    CHECK(lines[5].contains(QStringLiteral("mm")));
    CHECK(fem::app::cadReportLines(geom::CadReport{.unitAssumed = true}, true)
              .last()
              .contains(QStringLiteral("unit of the project")));
    using geom::CadReadReason;
    for (const auto reason :
         {CadReadReason::CannotOpen, CadReadReason::WrongFormat, CadReadReason::Corrupt,
          CadReadReason::Truncated, CadReadReason::UnsupportedVersion, CadReadReason::TooLarge,
          CadReadReason::Cancelled}) {
        CHECK_FALSE(fem::app::cadReadErrorText({.reason = reason}).isEmpty());
    }
    CHECK(fem::app::cadReadErrorText({.reason = CadReadReason::Corrupt, .line = 12})
              .contains(QStringLiteral("12")));
    CHECK(fem::app::cadReadErrorText(
              {.reason = CadReadReason::WrongFormat, .detail = std::string(geom::kDwgFormat)})
              .contains(QStringLiteral("DWG")));
    for (const auto reason : {geom::CadWriteReason::Nothing, geom::CadWriteReason::CannotWrite,
                              geom::CadWriteReason::Failed, geom::CadWriteReason::Cancelled}) {
        CHECK_FALSE(fem::app::cadWriteErrorText({.reason = reason}).isEmpty());
    }
    CHECK(fem::app::isCadImportCommand(QStringLiteral(" import ")));
    CHECK(fem::app::isCadExportCommand(QStringLiteral("EXP")));
    CHECK_FALSE(fem::app::isCadExportCommand(QStringLiteral("EXPLODE")));
}

TEST_CASE("the CAD job works off the interface thread, one at a time", "[app][cad]")
{
    fem::app::test::ensureWidgetsApplication();
    CadJob job;
    int progress = 0;
    std::shared_ptr<const geom::CadImport> result;
    QString failure;
    QEventLoop loop;
    QObject::connect(&job, &CadJob::progress, &job, [&](double) { ++progress; });
    QObject::connect(&job, &CadJob::imported, &loop,
                     [&](const QString&, std::shared_ptr<const geom::CadImport> in) {
                         result = std::move(in);
                         loop.quit();
                     });
    QObject::connect(&job, &CadJob::failed, &loop, [&](const QString&, const QString& message) {
        failure = message;
        loop.quit();
    });
    const auto wait = [&] {
        QTimer::singleShot(60000, &loop, &QEventLoop::quit);
        loop.exec();
    };
    REQUIRE(job.import(fixture("part_mm.step"), 1e-3));
    CHECK(job.isRunning());
    CHECK_FALSE(job.import(fixture("part_mm.step"), 1e-3)); // one at a time
    wait();
    CHECK_FALSE(job.isRunning());
    REQUIRE(result != nullptr);
    CHECK(result->entities.size() == 1);
    CHECK(progress > 0);

    // Cancelled at once: failed with the cancel.
    REQUIRE(job.import(fixture("assembly.step"), 1e-3));
    job.cancel();
    wait();
    CHECK(failure == fem::app::cadReadErrorText({.reason = geom::CadReadReason::Cancelled}));
}

TEST_CASE("File > Import CAD adds the file as one step of the undo", "[app][cad]")
{
    Window w;
    // A mm project, the file in mm.
    const std::size_t before = w.drawing().size();
    w.answers.importPath = fixture("styled.step");
    w.action(QStringLiteral("Import &CAD..."))->trigger();
    const Outcome out = w.wait();
    REQUIRE(out.kind == "imported");
    CHECK(out.added == 2);
    CHECK(w.drawing().size() == before + 2);
    CHECK(countOf<geom::SolidEntity>(w.drawing()) == 2);
    CHECK(w.viewport->drawingSelection().size() == 2);
    CHECK(out.lines.first().contains(QStringLiteral("2 solid(s)")));
    CHECK(w.drawing().findLayer(std::string_view("Walls")) != nullptr);
    // One step: undone and redone.
    QUndoStack* undo = w.drafting->undoStack();
    undo->undo();
    CHECK(w.drawing().size() == before);
    undo->redo();
    CHECK(w.drawing().size() == before + 2);
}

TEST_CASE("IMPORT on the command line; a DXF; nothing and bad files", "[app][cad]")
{
    Window w;
    w.answers.importPath = dxfFile("r2013.dxf");
    w.drafting->enterText(QStringLiteral("IMPORT"));
    Outcome out = w.wait();
    REQUIRE(out.kind == "imported");
    CHECK(out.added == 5);
    CHECK(out.lines.join(QLatin1Char('\n')).contains(QStringLiteral("MTEXT")));

    // Nothing importable: the report, no step of the undo.
    const int steps = w.drafting->undoStack()->count();
    const QTemporaryDir dir;
    const QString empty = dir.filePath(QStringLiteral("empty.dxf"));
    {
        QFile file(empty);
        REQUIRE(file.open(QIODevice::WriteOnly));
        file.write("0\nSECTION\n2\nENTITIES\n0\nMTEXT\n8\n0\n0\nENDSEC\n0\nEOF\n");
    }
    w.window->importCad(empty);
    out = w.wait();
    REQUIRE(out.kind == "imported");
    CHECK(out.added == 0);
    CHECK(out.lines.first() == fem::app::cadNothingImported());
    CHECK(w.drafting->undoStack()->count() == steps);

    // A bad file: the message, the drawing as it was.
    const std::size_t size = w.drawing().size();
    w.window->importCad(dxfFile("bad_code.dxf"));
    out = w.wait();
    REQUIRE(out.kind == "failed");
    CHECK(out.message.contains(QStringLiteral("9")));
    CHECK(w.drawing().size() == size);

    // Cancelled: the drawing as it was.
    w.window->importCad(fixture("assembly.step"));
    w.window->cancelCad();
    out = w.wait();
    REQUIRE(out.kind == "failed");
    CHECK(w.drawing().size() == size);
}

TEST_CASE("Export CAD, all or the selection, STEP and DXF", "[app][cad]")
{
    Window w;
    w.answers.importPath = dxfFile("r2013.dxf");
    w.window->importCad(w.answers.importPath);
    REQUIRE(w.wait().kind == "imported");
    const std::vector<geom::EntityId> imported = w.viewport->drawingSelection();
    REQUIRE(imported.size() == 5);

    // With a selection, asked: all.
    w.answers.exportPath = w.folder.filePath(QStringLiteral("all.dxf"));
    w.answers.selection = false;
    w.action(QStringLiteral("Export C&AD..."))->trigger();
    Outcome out = w.wait();
    REQUIRE(out.kind == "exported");
    CHECK(w.answers.askedSelection == 1);
    CHECK(w.answers.exportSuggested.endsWith(QStringLiteral(".step")));
    auto back = fem::io::readDxf(w.answers.exportPath.toStdU16String(), 1e-3, {});
    REQUIRE(back.has_value());
    CHECK(back->entities.size() == 5);

    // EXPORT, the selection only, to STEP: the one line.
    w.viewport->setDrawingSelection({imported.front()});
    w.answers.exportPath = w.folder.filePath(QStringLiteral("one.step"));
    w.drafting->enterText(QStringLiteral("EXPORT"));
    w.drafting->enterText(QStringLiteral("S"));
    out = w.wait();
    REQUIRE(out.kind == "exported");
    CHECK(out.lines.first().contains(QStringLiteral("1 line")));
    const auto step = geom::readStepIges(w.answers.exportPath.toStdU16String(), 1e-3, {});
    REQUIRE(step.has_value());
    CHECK(step->entities.size() == 1);

    // Nothing to export: said without asking for a file.
    Window empty;
    empty.answers.exportPath = empty.folder.filePath(QStringLiteral("none.step"));
    empty.window->exportCad();
    CHECK_FALSE(QFile::exists(empty.answers.exportPath));
}

TEST_CASE("an imported drawing is saved, reopened and meshed", "[app][cad]")
{
    Window w;
    w.window->importCad(dxfFile("r2013.dxf"));
    REQUIRE(w.wait().kind == "imported");
    w.window->importCad(fixture("part_mm.step"));
    REQUIRE(w.wait().kind == "imported");
    const geom::Drawing& drawing = w.drawing();

    // A bar assignment on an imported line.
    const auto line = std::ranges::find_if(drawing.entities(), [](const geom::Entity& e) {
        return std::holds_alternative<geom::LineEntity>(e.shape);
    });
    REQUIRE(line != drawing.entities().end());
    {
        namespace st = fem::setup;
        using fem::setup::test::added;
        st::Document& d = w.model->documentForIds();
        added(d, st::addItem(
                     d, st::MaterialItem{
                            .id = {},
                            .data = {.name = "steel", .youngsModulus = 2.0e8, .poissonsRatio = 0.3},
                            .standard = {},
                            .grade = {},
                            .properties = {}}));
        added(d, st::addItem(d, st::SectionItem{
                                    .id = {},
                                    .data = {.name = "bar",
                                             .shape = fem::core::Rectangle{.b = 0.3, .h = 0.5}}}));
        added(d, st::assign(d, st::BarAssignment{.id = {},
                                                 .targets = fem::setup::test::entities({line->id}),
                                                 .data = {.elements = {},
                                                          .kind = fem::core::ElementKind::Beam2D,
                                                          .material = "steel",
                                                          .section = "bar"}}));
    }
    fem::io::Project project;
    project.drawing = drawing;
    project.document = w.model->document();
    const std::string bytes = fem::io::writeProject(project, "test", fem::io::ProjectFormat::Text);
    const auto read = fem::io::readProject(bytes);
    REQUIRE(read.has_value());
    REQUIRE(read->drawing.size() == drawing.size());
    for (std::size_t k = 0; k < drawing.size(); ++k) {
        CHECK(read->drawing.entities()[k].shape.index() == drawing.entities()[k].shape.index());
    }
    CHECK(read->document.items().size() == w.model->document().items().size());
    // The imported curves are meshed by MESH.
    int elements = -1;
    QEventLoop loop;
    QObject::connect(w.drafting, &DraftingController::meshGenerated, &loop,
                     [&](int /*nodes*/, int count, int /*groups*/) {
                         elements = count;
                         loop.quit();
                     });
    w.drafting->enterText(QStringLiteral("MESH"));
    w.drafting->enterText(QString());
    QTimer::singleShot(60000, &loop, &QEventLoop::quit);
    loop.exec();
    CHECK(elements > 0);
}

TEST_CASE("the texts of the CAD import and export are translated", "[app][cad]")
{
    QFile file(QStringLiteral(FEMAPP_SOURCE_DIR "/src/app/i18n/femapp_pt_BR.ts"));
    REQUIRE(file.open(QIODevice::ReadOnly));
    const QString ts = QString::fromUtf8(file.readAll());
    // Every message of the contexts of feature 020 has its translation.
    for (const QString& context :
         {QStringLiteral("fem::app::CadText"), QStringLiteral("fem::app::CadJob")}) {
        const qsizetype start =
            ts.indexOf(QStringLiteral("<name>") + context + QStringLiteral("</name>"));
        REQUIRE(start >= 0);
        const QString body = ts.mid(start, ts.indexOf(QStringLiteral("</context>"), start) - start);
        CHECK_FALSE(body.contains(QStringLiteral("unfinished")));
        CHECK(body.count(QStringLiteral("<message")) == body.count(QStringLiteral("<translation")));
    }
    for (const char* source : {"Import &amp;CAD...", "Export C&amp;AD...", "Importing %1...",
                               "Exporting %1...", "EXPORT [Selection/All] &lt;Selection&gt;:"}) {
        CHECK(ts.contains(QStringLiteral("<source>") + QString::fromUtf8(source) +
                          QStringLiteral("</source>")));
    }
}
