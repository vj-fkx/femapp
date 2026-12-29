// Feature 036, T06 (REQ-036-01, 02, 07, 09, 10): the connections to solids in
// the window, on the offscreen platform: the menu, the tree, the fields, the
// marks, the analysis, the project and the translations.

#include "analysis_job.hpp"
#include "drafting_controller.hpp"
#include "fields.hpp"
#include "main_window.hpp"
#include "model_controller.hpp"
#include "model_tree.hpp"
#include "widgets_application.hpp"

#include <fem/geom/drawing.hpp>
#include <fem/io/project.hpp>
#include <fem/mesher/drawing_mesher.hpp>
#include <fem/render/viewport.hpp>
#include <fem/setup/analysis.hpp>
#include <fem/setup/document.hpp>
#include <fem/setup/editing.hpp>

#include <QAction>
#include <QApplication>
#include <QCoreApplication>
#include <QDialog>
#include <QElapsedTimer>
#include <QEvent>
#include <QFile>
#include <QLabel>
#include <QMenu>
#include <QStatusBar>
#include <QString>
#include <QTimer>
#include <QTreeView>
#include <QUndoStack>

#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <functional>
#include <initializer_list>
#include <memory>
#include <optional>
#include <utility>
#include <variant>
#include <vector>

namespace {

namespace geom = fem::geom;
namespace s = fem::setup;
namespace c = fem::core;
using fem::app::DraftingController;
using fem::app::MainWindow;
using fem::app::ModelController;
using geom::EntityId;

struct Window
{
    std::unique_ptr<MainWindow> window;
    DraftingController* drafting = nullptr;
    ModelController* model = nullptr;
    fem::render::Viewport* viewport = nullptr;
    EntityId box{};    // [0, 2] x [0, 2] x [0, 1]
    EntityId column{}; // from (1, 1, 1), on its top, to (1, 1, 3)

    Window()
    {
        fem::app::test::ensureWidgetsApplication();
        qputenv("FEM_RHI_BACKEND", "null");
        window = std::make_unique<MainWindow>();
        window->setQuietMessages(true);
        drafting = window->findChild<DraftingController*>();
        model = window->findChild<ModelController*>();
        viewport = window->findChild<fem::render::Viewport*>();
        REQUIRE(drafting != nullptr);
        REQUIRE(model != nullptr);
        REQUIRE(viewport != nullptr);
        type({"BOX", "0,0,0", "2,2,0", "1"});
        box = last();
        REQUIRE(geom::isSolid(*drafting->drawing().find(box)));
        type({"LINE", "1,1,1", "1,1,3", ""});
        column = last();
        s::Document& d = model->documentForIds();
        model->push(s::addItem(d, s::MaterialItem{.id = {},
                                                  .data = {.name = "concrete",
                                                           .youngsModulus = 3.0e7,
                                                           .poissonsRatio = 0.2},
                                                  .standard = {},
                                                  .grade = {},
                                                  .properties = {}}),
                    QStringLiteral("material"));
    }

    void type(std::initializer_list<const char*> lines) const
    {
        for (const char* line : lines) {
            drafting->enterText(QString::fromLatin1(line));
        }
        REQUIRE_FALSE(drafting->isCommandActive());
    }

    [[nodiscard]] EntityId last() const
    {
        REQUIRE_FALSE(drafting->drawing().entities().empty());
        return drafting->drawing().entities().back().id;
    }

    void trigger(const char* menu, const char* action) const
    {
        for (const QMenu* m : window->findChildren<QMenu*>()) {
            if (m->title() != QString::fromUtf8(menu)) {
                continue;
            }
            for (QAction* a : m->actions()) {
                if (a->text() == QString::fromUtf8(action)) {
                    a->trigger();
                    return;
                }
            }
        }
        FAIL("no action " << menu << " > " << action);
    }

    // The item selected in the model tree, or none.
    void selectInTree(std::optional<s::ItemId> id) const
    {
        for (auto* view : window->findChildren<QTreeView*>()) {
            if (const auto* tree = qobject_cast<const fem::app::ModelTree*>(view->model())) {
                view->setCurrentIndex(id ? tree->indexOf(*id) : QModelIndex());
                return;
            }
        }
        FAIL("no model tree");
    }

    [[nodiscard]] QString message() const { return window->statusBar()->currentMessage(); }
};

// Accepts the next modal dialog; `text` takes its labels.
void acceptNextDialog(QStringList* text = nullptr)
{
    auto attempt = std::make_shared<std::function<void()>>();
    *attempt = [attempt, text] {
        if (auto* dialog = qobject_cast<QDialog*>(QApplication::activeModalWidget())) {
            if (text != nullptr) {
                for (const QLabel* label : dialog->findChildren<QLabel*>()) {
                    text->append(label->text());
                }
            }
            dialog->accept();
            return;
        }
        QTimer::singleShot(10, *attempt);
    };
    QTimer::singleShot(0, *attempt);
}

template <typename T>
std::vector<T> itemsOf(const ModelController& model)
{
    std::vector<T> found;
    for (const s::Item& item : model.document().items()) {
        if (const auto* t = std::get_if<T>(&item)) {
            found.push_back(*t);
        }
    }
    return found;
}

} // namespace

TEST_CASE("REQ-036-02, 10: connections to solids from the menu", "[app][mixed][mixed_ui]")
{
    const Window w;
    // What is selected.
    w.viewport->setDrawingSelection({w.column});
    QStringList dialog;
    acceptNextDialog(&dialog);
    w.trigger("&Model", "Connec&t to Solids...");
    CHECK(dialog.contains(QStringLiteral("1 drawing object(s) selected")));
    CHECK(dialog.contains(QStringLiteral("Kind")));
    CHECK(dialog.contains(QStringLiteral("Reach (0: automatic)")));
    auto connections = itemsOf<s::SolidConnectionItem>(*w.model);
    REQUIRE(connections.size() == 1);
    CHECK(connections.front().targets.entities == std::vector{w.column});
    CHECK_FALSE(connections.front().data.all);

    // Nothing selected: everything.
    w.viewport->setDrawingSelection({});
    acceptNextDialog();
    w.trigger("&Model", "Connec&t to Solids...");
    connections = itemsOf<s::SolidConnectionItem>(*w.model);
    REQUIRE(connections.size() == 2);
    CHECK(connections.back().data.all);
    CHECK(connections.back().targets.empty());
    w.model->undoStack()->undo();
    CHECK(itemsOf<s::SolidConnectionItem>(*w.model).size() == 1);
    w.model->undoStack()->redo();

    // In the tree, and its fields.
    for (auto* view : w.window->findChildren<QTreeView*>()) {
        if (const auto* tree = qobject_cast<const fem::app::ModelTree*>(view->model())) {
            const QModelIndex row = tree->indexOf(connections.back().id);
            REQUIRE(row.isValid());
            CHECK(tree->data(row, Qt::DisplayRole).toString() ==
                  QStringLiteral("Connection to solids: Rigid (forces and moments) "
                                 "(all bars and shells)"));
        }
    }
    w.selectInTree(connections.front().id);
    s::Item item = connections.front();
    const auto fields = fem::app::fieldsOf(item, w.model->document());
    REQUIRE(fields.size() == 2);
    CHECK(fields[0].set(item, fem::app::FieldValue{1}));
    CHECK(std::get<s::SolidConnectionItem>(item).data.kind == c::ConnectionKind::Hinge);
    CHECK_FALSE(fields[1].set(item, fem::app::FieldValue{-1.0}));
    CHECK(fields[1].set(item, fem::app::FieldValue{0.05}));
    CHECK(std::get<s::SolidConnectionItem>(item).data.reach == 0.05);

    // REQ-036-07
    s::Item offset = s::OffsetItem{};
    const auto offsets = fem::app::fieldsOf(offset, w.model->document());
    REQUIRE(offsets.size() == 3);
    CHECK(offsets[2].label == QStringLiteral("Along the shell normal"));
    CHECK(offsets[2].set(offset, fem::app::FieldValue{-0.2}));
    CHECK(std::get<s::OffsetItem>(offset).data.alongNormal == -0.2);
}

TEST_CASE("REQ-036-01, 09, 10: a column on a block, meshed, joined, solved and reopened",
          "[app][mixed][mixed_ui]")
{
    const Window w;
    s::Document& d = w.model->documentForIds();
    const auto push = [&](const s::EditResult& edit) {
        REQUIRE(edit.has_value());
        w.model->push(*edit, QStringLiteral("item"));
    };
    push(s::addItem(d, s::LoadCase{.id = {}, .name = "Q", .standard = {}, .category = {}}));
    const s::ItemId load = itemsOf<s::LoadCase>(*w.model).front().id;
    c::Section square{.name = "square", .area = 0.09};
    square.inertiaY = square.inertiaZ = 6.75e-4;
    square.torsionConstant = 1.14e-3;
    push(s::addItem(d, s::SectionItem{.id = {}, .data = square}));
    s::BarAssignment bars{.id = {}, .targets = {}, .data = {}};
    bars.targets.entities = {w.column};
    bars.data.kind = c::ElementKind::Beam3D;
    bars.data.material = "concrete";
    bars.data.section = "square";
    push(s::assign(d, bars));
    s::SolidAssignmentItem solid{.id = {}, .targets = {}, .data = {}};
    solid.targets.entities = {w.box};
    solid.data.material = "concrete";
    push(s::assign(d, solid));

    w.drafting->enterText(QStringLiteral("MESH"));
    w.drafting->enterText(QStringLiteral("0.5"));
    const auto until = [](const std::function<bool()>& done) {
        QElapsedTimer timer;
        timer.start();
        while (!done() && timer.elapsed() < 60000) {
            QCoreApplication::processEvents(QEventLoop::AllEvents, 20);
        }
        return done();
    };
    REQUIRE(until([&] { return w.model->mesh().mesh != nullptr; }));
    const c::Mesh& mesh = *w.model->mesh().mesh;
    s::SupportItem base{.id = {}, .targets = {}, .held = {true, true, true}};
    base.targets.meshGeneration = w.model->mesh().generation;
    s::LoadItem push10{.id = {},
                       .loadCase = load,
                       .targets = {},
                       .action = c::NodalForce{.nodes = {}, .force = {10.0, 0.0, 0.0}}};
    push10.targets.meshGeneration = w.model->mesh().generation;
    for (c::NodeIndex n = 0; n < mesh.nodeCount(); ++n) {
        const Eigen::Vector3d x = mesh.nodeCoordinates(n);
        if (std::abs(x.z()) < 1e-9) {
            base.targets.nodes.push_back(mesh.nodeId(n));
        } else if (std::abs(x.z() - 3.0) < 1e-9) {
            push10.targets.nodes.push_back(mesh.nodeId(n));
        }
    }
    REQUIRE(push10.targets.nodes.size() == 1);
    push(s::assign(d, base));
    push(s::addItem(d, push10));
    // The symbols are rebuilt on a timer: first with the new force, and no mark.
    REQUIRE(until([&] { return !w.model->symbols()->forces.empty(); }));
    CHECK(w.model->symbols()->connections.empty());
    push(s::addItem(d, s::SolidConnectionItem{.id = {}, .targets = {}, .data = {.all = true}}));
    // REQ-036-10: a mark on the foot of the column.
    REQUIRE(until([&] { return !w.model->symbols()->connections.empty(); }));
    REQUIRE(w.model->symbols()->connections.size() == 1);
    CHECK((w.model->symbols()->connections.front() - Eigen::Vector3d(1, 1, 1)).norm() < 1e-9);

    auto* job = w.window->findChild<fem::app::AnalysisJob*>();
    REQUIRE(job != nullptr);
    w.trigger("&Analysis", "&Run analysis");
    REQUIRE(until([&] { return w.model->results().find(load) != nullptr && !job->isRunning(); }));
    const auto result = w.model->results().share(load);
    const c::StaticResult* solved = s::staticOf(*result);
    REQUIRE(solved != nullptr);
    CHECK(solved->solids.any());
    double reaction = 0.0;
    for (const Eigen::Vector3d& r : solved->reactions) {
        reaction += r.x();
    }
    CHECK(std::abs(reaction + 10.0) < 1e-6);

    fem::io::Project project;
    project.document = w.model->document();
    project.meshes.push_back({.mesh = result->mesh, .map = w.model->mesh().map});
    project.mesh = 0;
    project.results.push_back({.result = result, .current = true});
    const auto read = fem::io::readProject(
        fem::io::writeProject(project, "test", fem::io::ProjectFormat::Binary));
    REQUIRE(read.has_value());
    CHECK(s::staticOf(*read->results.at(0).result)->rotations == solved->rotations);
    CHECK(std::ranges::count_if(read->document.items(), [](const s::Item& i) {
              return std::holds_alternative<s::SolidConnectionItem>(i);
          }) == 1);
}

TEST_CASE("REQ-036-10: the texts of the connections are translated", "[app][mixed][i18n]")
{
    QFile file(QStringLiteral(FEMAPP_SOURCE_DIR "/src/app/i18n/femapp_pt_BR.ts"));
    REQUIRE(file.open(QIODevice::ReadOnly));
    const QString ts = QString::fromUtf8(file.readAll());
    const std::vector<std::pair<const char*, std::vector<const char*>>> expected{
        {"fem::app::MainWindow",
         {"Connec&amp;t to Solids...", "Connect to solids", "connect to solids",
          "Connect all bars and shells to solids"}},
        {"fem::app::FieldText", {"Along the shell normal", "Reach (0: automatic)"}},
        {"fem::app::ModelTree", {"all bars and shells", "%1: %2 (%3)"}},
        {"fem::app::ShellText",
         {"Connection to solids", "Connections to solids", "Rigid (forces and moments)",
          "Hinge (forces only)"}},
    };
    for (const auto& [context, sources] : expected) {
        const qsizetype start = ts.indexOf(QStringLiteral("<name>%1</name>").arg(context));
        REQUIRE(start >= 0);
        const QString body = ts.mid(start, ts.indexOf(QStringLiteral("</context>"), start) - start);
        for (const char* source : sources) {
            INFO(context << ": " << source);
            CHECK(body.contains(QStringLiteral("<source>") + QString::fromUtf8(source) +
                                QStringLiteral("</source>")));
        }
    }
}
