// Feature 028, T13 (REQ-028-10, 13, 17, 21): the quadratic elements in the
// window, on the offscreen platform: Tools > Mesh Order with undo, the
// MESH report of a quadratic mesh, the integration of the 2D and 3D
// assignments in the properties panel and the model tree, and the query and
// the tables of the stresses at all the nodes of a Quad8 and a Tet10.
// Feature 029, T12 (REQ-029-07, 10, 18): the quadratic family in the menu,
// with undo, and the family, the nodes on the geometry and the curved edges
// kept straight in the MESH report.

#include "command_line_widget.hpp"
#include "drafting_controller.hpp"
#include "fields.hpp"
#include "line_mesh_text.hpp"
#include "main_window.hpp"
#include "model_controller.hpp"
#include "model_tree.hpp"
#include "plane_text.hpp"
#include "property_panel.hpp"
#include "result_display_settings.hpp"
#include "result_view.hpp"
#include "results_model.hpp"
#include "widgets_application.hpp"

#include <fem/core/element_type.hpp>
#include <fem/core/mesh_builder.hpp>
#include <fem/geom/drawing.hpp>
#include <fem/render/viewport.hpp>

#include <QAction>
#include <QComboBox>
#include <QCoreApplication>
#include <QElapsedTimer>
#include <QFormLayout>
#include <QLabel>
#include <QMenu>
#include <QPlainTextEdit>
#include <QString>
#include <QStringList>
#include <QUndoStack>

#include <catch2/catch_test_macros.hpp>

#include <cstddef>
#include <cstdint>
#include <functional>
#include <initializer_list>
#include <limits>
#include <memory>
#include <optional>
#include <stdexcept>
#include <utility>
#include <variant>
#include <vector>

namespace quadratic_ui {
namespace {

namespace c = fem::core;
namespace geom = fem::geom;
namespace s = fem::setup;
using c::ResultQuantity;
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
    int elements = -1;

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
        QObject::connect(drafting, &DraftingController::meshGenerated, drafting,
                         [this](int /*nodes*/, int e, int /*groups*/) { elements = e; });
    }

    void type(std::initializer_list<const char*> lines) const
    {
        for (const char* line : lines) {
            drafting->enterText(QString::fromLatin1(line));
        }
    }

    [[nodiscard]] QString history() const
    {
        return window->findChild<fem::app::CommandLineWidget*>()
            ->findChild<QPlainTextEdit*>()
            ->toPlainText();
    }

    [[nodiscard]] EntityId last() const { return drafting->drawing().entities().back().id; }

    [[nodiscard]] geom::ElementOrder order() const
    {
        return drafting->drawing().meshSettings().order;
    }

    [[nodiscard]] geom::ElementFamily family() const
    {
        return drafting->drawing().meshSettings().family;
    }

    // A 4 x 2 rectangle made a region, structured: 4 x 2 elements.
    [[nodiscard]] EntityId structuredRegion() const
    {
        type({"RECTANG", "0,0", "4,2"});
        viewport->setDrawingSelection(std::vector{last()});
        type({"REGION"});
        if (drafting->isCommandActive()) {
            type({""});
        }
        REQUIRE_FALSE(drafting->isCommandActive());
        const EntityId region = last();
        viewport->setDrawingSelection(std::vector{region});
        type({"MR", "M", "S", ""});
        return region;
    }
};

// Processes events until `done` (at most `ms`).
bool waitUntil(const std::function<bool()>& done, int ms = 60000)
{
    QElapsedTimer timer;
    timer.start();
    while (!done() && timer.elapsed() < ms) {
        QCoreApplication::processEvents(QEventLoop::AllEvents, 20);
    }
    return done();
}

QMenu* menuOf(const MainWindow& window, const QString& title)
{
    QMenu* found = nullptr;
    for (QMenu* menu : window.findChildren<QMenu*>()) {
        if (menu->title() == title) {
            found = menu;
        }
    }
    INFO("the menu " << title.toStdString());
    REQUIRE(found != nullptr);
    return found;
}

QAction* actionIn(const QMenu& menu, const QString& text)
{
    QAction* found = nullptr;
    for (QAction* action : menu.actions()) {
        if (action->text() == text) {
            found = action;
            break;
        }
    }
    INFO("no action " << text.toStdString());
    REQUIRE(found != nullptr);
    return found;
}

// The editor of the row labelled `label` of the panel, or nullptr.
template <typename Editor>
Editor* editorOf(const QWidget& panel, const QString& label)
{
    for (QLabel* l : panel.findChildren<QLabel*>()) {
        if (l->text() != label || l->parentWidget() == nullptr) {
            continue;
        }
        auto* form = qobject_cast<QFormLayout*>(l->parentWidget()->layout());
        if (form == nullptr) {
            continue;
        }
        int row = -1;
        QFormLayout::ItemRole role{};
        form->getWidgetPosition(l, &row, &role);
        QLayoutItem* field = row >= 0 ? form->itemAt(row, QFormLayout::FieldRole) : nullptr;
        if (auto* editor = qobject_cast<Editor*>(field != nullptr ? field->widget() : nullptr)) {
            return editor;
        }
    }
    return nullptr;
}

template <typename T>
T checked(c::Expected<T> value)
{
    if (!value) {
        throw std::runtime_error(value.error().message);
    }
    return std::move(*value);
}

// One element of `type` on its reference nodes (ids from 11), element 7, in
// the group "part".
std::shared_ptr<const c::Mesh> oneElement(c::ElementType type)
{
    c::MeshBuilder builder;
    const auto reference = c::referenceNodeCoordinates(type);
    std::vector<c::ExternalId> ids;
    for (std::size_t k = 0; k < reference.size(); ++k) {
        const auto& p = reference[k];
        ids.push_back(static_cast<c::ExternalId>(11 + k));
        (void)checked(builder.addNode(ids.back(), Eigen::Vector3d(p[0], p[1], p[2])));
    }
    const c::ElementHandle element = checked(builder.addElement(type, 7, ids));
    if (!builder.addGroup("part", c::elementTypeInfo(type).dimension, {element})) {
        throw std::runtime_error("group");
    }
    return std::make_shared<const c::Mesh>(checked(builder.build()));
}

// A result of one element of `type`: σx = k at its node k (from 1), 100 at
// its centroid.
c::StaticResult resultOf(c::ElementType type)
{
    c::StaticResult r;
    r.mesh = oneElement(type);
    const auto nodes = static_cast<std::size_t>(r.mesh->nodeCount());
    r.displacements.assign(nodes, Eigen::Vector3d::Zero());
    r.rotations.assign(nodes, Eigen::Vector3d::Zero());
    r.reactions.assign(nodes, Eigen::Vector3d::Zero());
    r.reactionMoments.assign(nodes, Eigen::Vector3d::Zero());
    const double nan = std::numeric_limits<double>::quiet_NaN();
    r.axialForce.assign(1, nan);
    r.strain.assign(1, nan);
    r.stress.assign(1, nan);
    r.beams.resize(1);
    const auto count = static_cast<std::uint32_t>(nodes);
    if (c::elementTypeInfo(type).dimension == 2) {
        r.planeGroup = {0};
        r.planeState = c::PlaneState::PlaneStress;
        const std::uint32_t first = r.planes.appendElement(count);
        for (std::uint32_t k = 0; k < count; ++k) {
            r.planes.stress[first + k] = {.xx = 1.0 + k, .yy = 0.0, .xy = 0.0, .zz = 0.0};
        }
        r.planes.centroidStress.back() = {.xx = 100.0, .yy = 0.0, .xy = 0.0, .zz = 0.0};
    } else {
        r.solidGroup = {0};
        const std::uint32_t first = r.solids.appendElement(count);
        for (std::uint32_t k = 0; k < count; ++k) {
            r.solids.stress[first + k] = {.xx = 1.0 + k};
        }
        r.solids.centroidStress.back() = {.xx = 100.0};
    }
    r.springForces.assign(nodes, Eigen::Vector3d::Zero());
    r.springMoments.assign(nodes, Eigen::Vector3d::Zero());
    return r;
}

std::shared_ptr<const s::AnalysisResult> analysisOf(c::StaticResult r)
{
    auto out = std::make_shared<s::AnalysisResult>();
    out->settings.type = s::AnalysisType::Linear;
    out->mesh = r.mesh;
    out->data = std::move(r);
    return out;
}

// The text of the query label of `out`; empty without one.
QString queryOf(const fem::render::ResultAnnotations& out)
{
    for (const fem::render::ResultLabel& label : out.labels) {
        if (label.kind == fem::render::ResultLabel::Kind::Query) {
            return label.text;
        }
    }
    return {};
}

int linesStartingWith(const QString& text, const QString& start)
{
    int count = 0;
    for (const QString& line : text.split(QLatin1Char('\n'))) {
        count += line.startsWith(start) ? 1 : 0;
    }
    return count;
}

} // namespace
} // namespace quadratic_ui

using namespace quadratic_ui;

TEST_CASE("REQ-028-13: Tools > Mesh Order sets the order, one undo step",
          "[quadratic][quadratic_ui]")
{
    const Window w;
    QMenu* order = menuOf(*w.window, QStringLiteral("Mesh &Order"));
    CHECK_FALSE(order->menuAction()->statusTip().isEmpty());
    QAction* linear = actionIn(*order, QStringLiteral("&Linear"));
    QAction* quadratic = actionIn(*order, QStringLiteral("&Quadratic"));
    CHECK(quadratic->isCheckable());
    CHECK(quadratic->statusTip().contains(QStringLiteral("MESHORDER")));
    emit order->aboutToShow();
    CHECK(linear->isChecked());
    CHECK_FALSE(quadratic->isChecked());

    QUndoStack* undo = w.drafting->undoStack();
    const int steps = undo->count();
    quadratic->trigger();
    CHECK_FALSE(w.drafting->isCommandActive());
    CHECK(w.order() == geom::ElementOrder::Quadratic);
    CHECK(undo->count() == steps + 1);
    // Again: nothing to undo.
    quadratic->trigger();
    CHECK(undo->count() == steps + 1);

    // Undone: linear again, and the menu shows it.
    undo->undo();
    CHECK(w.order() == geom::ElementOrder::Linear);
    emit order->aboutToShow();
    CHECK(linear->isChecked());
    CHECK_FALSE(quadratic->isChecked());
    undo->redo();
    emit order->aboutToShow();
    CHECK(quadratic->isChecked());
}

TEST_CASE("REQ-028-17: MESH of a quadratic order says so in its report",
          "[quadratic][quadratic_ui]")
{
    const Window w;
    (void)w.structuredRegion();
    w.type({"MESHORDER", "Q"});
    CHECK(w.order() == geom::ElementOrder::Quadratic);
    w.type({"MESH", "1"});
    REQUIRE(waitUntil([&] { return w.elements >= 0; }));
    CHECK(w.elements == 8);
    const QString history = w.history();
    CHECK(history.contains(QStringLiteral("Elements: 8 Quad8.")));
    // 5 x 3 corners; 12 horizontal and 10 vertical edges.
    CHECK(history.contains(
        QStringLiteral("Element order: quadratic, Serendipity (22 mid-edge node(s) "
                       "added).")));
}

TEST_CASE("REQ-029-10: Tools > Mesh Order sets the family, one undo step",
          "[quadratic][quadratic_ui]")
{
    const Window w;
    QMenu* order = menuOf(*w.window, QStringLiteral("Mesh &Order"));
    QAction* linear = actionIn(*order, QStringLiteral("&Linear"));
    QAction* serendipity = actionIn(*order, QStringLiteral("&Serendipity"));
    QAction* lagrange = actionIn(*order, QStringLiteral("L&agrange"));
    // After a separator, apart from the order.
    const QList<QAction*> actions = order->actions();
    const qsizetype at = actions.indexOf(serendipity);
    REQUIRE(at > 0);
    CHECK(actions.at(at - 1)->isSeparator());
    CHECK(actions.indexOf(lagrange) == at + 1);
    CHECK(serendipity->isCheckable());
    CHECK(lagrange->isCheckable());
    CHECK(serendipity->actionGroup() != nullptr);
    CHECK(serendipity->actionGroup() == lagrange->actionGroup());
    CHECK(serendipity->actionGroup() != linear->actionGroup());
    CHECK(lagrange->statusTip().contains(QStringLiteral("MESHORDER")));
    emit order->aboutToShow();
    CHECK(serendipity->isChecked());
    CHECK_FALSE(lagrange->isChecked());
    CHECK(linear->isChecked());

    QUndoStack* undo = w.drafting->undoStack();
    const int steps = undo->count();
    lagrange->trigger();
    CHECK_FALSE(w.drafting->isCommandActive());
    CHECK(w.family() == geom::ElementFamily::Lagrange);
    CHECK(w.order() == geom::ElementOrder::Linear); // the order is kept
    CHECK(undo->count() == steps + 1);
    CHECK(w.history().contains(QStringLiteral("Quadratic family: Lagrange.")));
    emit order->aboutToShow();
    CHECK(lagrange->isChecked());
    CHECK_FALSE(serendipity->isChecked());
    CHECK(linear->isChecked());
    // Again: nothing to undo.
    lagrange->trigger();
    CHECK(undo->count() == steps + 1);

    // Undone: Serendipity again, and the menu shows it; redone: Lagrange.
    undo->undo();
    CHECK(w.family() == geom::ElementFamily::Serendipity);
    emit order->aboutToShow();
    CHECK(serendipity->isChecked());
    CHECK_FALSE(lagrange->isChecked());
    undo->redo();
    CHECK(w.family() == geom::ElementFamily::Lagrange);
    emit order->aboutToShow();
    CHECK(lagrange->isChecked());

    serendipity->trigger();
    CHECK(w.family() == geom::ElementFamily::Serendipity);
    CHECK(undo->count() == steps + 2);
}

TEST_CASE("REQ-029-10: MESH of the Lagrange family names it in its report",
          "[quadratic][quadratic_ui]")
{
    const Window w;
    (void)w.structuredRegion();
    w.type({"MESHORDER", "Q"});
    w.type({"MESHORDER", "F", "L"});
    CHECK(w.family() == geom::ElementFamily::Lagrange);
    w.type({"MESH", "1"});
    REQUIRE(waitUntil([&] { return w.elements >= 0; }));
    CHECK(w.elements == 8);
    const QString history = w.history();
    CHECK(history.contains(QStringLiteral("Elements: 8 Quad9.")));
    // 22 mid-edge nodes, as Serendipity, and one at the centre of each quad.
    CHECK(history.contains(QStringLiteral(
        "Element order: quadratic, Lagrange (22 mid-edge node(s) and 8 centre node(s) added).")));
}

TEST_CASE("REQ-029-07: the report says the nodes on the geometry and the edges kept straight",
          "[quadratic][quadratic_ui]")
{
    const Window w;
    const EntityId region = w.structuredRegion();
    w.type({"CIRCLE", "10,0", "1"});
    const EntityId circle = w.last();
    const geom::Drawing& drawing = w.drafting->drawing();

    fem::mesher::DrawingMeshReport report;
    report.nodes = 37;
    report.elements = 8;
    report.order = geom::ElementOrder::Quadratic;
    report.midNodes = 22;
    const auto joined = [&] {
        return fem::app::meshReportLines(report, 20, &drawing).join(QLatin1Char('\n'));
    };
    // Straight edges only: nothing on the geometry, nothing kept straight.
    CHECK_FALSE(joined().contains(QStringLiteral("on the geometry")));
    CHECK_FALSE(joined().contains(QStringLiteral("kept straight")));

    report.onGeometry = 6;
    CHECK(joined().contains(QStringLiteral("6 mid-edge node(s) on the geometry.")));
    CHECK_FALSE(joined().contains(QStringLiteral("kept straight")));

    report.straightened = 3;
    report.straightItems = {region, circle};
    const QString text = joined();
    INFO(text.toStdString());
    const auto regionId = QString::number(static_cast<std::uint64_t>(region));
    const auto circleId = QString::number(static_cast<std::uint64_t>(circle));
    CHECK(text.contains(QStringLiteral("3 curved edge(s) kept straight to keep the elements "
                                       "valid: Region %1, Entity %2.")
                            .arg(regionId, circleId)));
    // More items than the report lists.
    const QString cut = fem::app::meshReportLines(report, 1, &drawing).join(QLatin1Char('\n'));
    CHECK(cut.contains(QStringLiteral("valid: Region %1, 1 more.").arg(regionId)));
    // Without the items.
    report.straightItems.clear();
    CHECK(joined().contains(
        QStringLiteral("3 curved edge(s) kept straight to keep the elements valid.")));
}

TEST_CASE("REQ-028-10: the integration of the assignments, edited with undo",
          "[quadratic][quadratic_ui]")
{
    const Window w;
    REQUIRE(w.model
                ->add(
                    s::MaterialItem{
                        .id = {},
                        .data = {.name = "steel", .youngsModulus = 2.0e8, .poissonsRatio = 0.3},
                        .standard = {},
                        .grade = {},
                        .properties = {}},
                    QStringLiteral("material"))
                .has_value());
    const s::ItemId plane =
        w.model->add(fem::app::newPlaneAssignment(w.model->document()), QStringLiteral("plane"))
            .value_or(s::ItemId{});
    const s::ItemId solid =
        w.model->add(fem::app::newSolidAssignment(w.model->document()), QStringLiteral("solid"))
            .value_or(s::ItemId{});
    auto* panel = w.window->findChild<fem::app::PropertyPanel*>();
    auto* tree = w.window->findChild<fem::app::ModelTree*>();
    REQUIRE(panel != nullptr);
    REQUIRE(tree != nullptr);
    const auto integrationOf = [&](s::ItemId id) {
        const s::Item* item = w.model->document().find(id);
        REQUIRE(item != nullptr);
        if (const auto* p = std::get_if<s::PlaneAssignmentItem>(item)) {
            return p->data.integration;
        }
        return std::get<s::SolidAssignmentItem>(*item).data.integration;
    };
    for (const s::ItemId id : {plane, solid}) {
        panel->showItem(id);
        QCoreApplication::sendPostedEvents(nullptr, QEvent::DeferredDelete);
        auto* combo = editorOf<QComboBox>(*panel, QStringLiteral("Integration"));
        REQUIRE(combo != nullptr);
        REQUIRE(combo->count() == 2);
        CHECK(combo->itemText(0) == QStringLiteral("Full"));
        CHECK(combo->itemText(1) == QStringLiteral("Reduced (may show spurious modes)"));
        CHECK(combo->currentIndex() == 0);
        CHECK(editorOf<QLabel>(*panel, QStringLiteral("Note")) == nullptr);

        const int steps = w.model->undoStack()->index();
        combo->setCurrentIndex(1);
        emit combo->activated(1);
        CHECK(integrationOf(id) == c::Integration::Reduced);
        CHECK(w.model->undoStack()->index() == steps + 1);
        const s::Item* item = w.model->document().find(id);
        REQUIRE(item != nullptr);
        CHECK(tree->label(*item).contains(QStringLiteral("reduced integration")));
        // The note of the types it applies to.
        QCoreApplication::sendPostedEvents(nullptr, QEvent::DeferredDelete);
        const auto* note = editorOf<QLabel>(*panel, QStringLiteral("Note"));
        REQUIRE(note != nullptr);
        CHECK(note->text() == fem::app::reducedIntegrationNote(id == solid));

        w.model->undoStack()->undo();
        CHECK(integrationOf(id) == c::Integration::Full);
        const s::Item* undone = w.model->document().find(id);
        REQUIRE(undone != nullptr);
        CHECK_FALSE(tree->label(*undone).contains(QStringLiteral("reduced integration")));
    }
}

TEST_CASE("REQ-028-21: the query of a Quad8 and a Tet10 lists all their nodes",
          "[quadratic][quadratic_ui]")
{
    fem::app::test::ensureWidgetsApplication();
    SECTION("Quad8")
    {
        const auto result = analysisOf(resultOf(c::ElementType::Quad8));
        const auto prepared = fem::app::prepareResult(result, 0, ResultQuantity::Sxx);
        REQUIRE(prepared->planeScene);
        fem::app::AnnotationInput in;
        in.result = result.get();
        in.fields = &prepared->fields;
        in.shape = prepared->shape.get();
        in.field = &prepared->field;
        in.settings.quantity = ResultQuantity::Sxx;
        in.planeCorners = &prepared->planeScene->corners();
        in.planeField = &prepared->planeField;
        in.planeQuery = fem::render::PlanePick{
            .element = 0, .xi = Eigen::Vector2d(-1.0, -1.0), .corner = 0, .node = 0};
        const QString query = queryOf(fem::app::annotationsFor(in));
        INFO(query.toStdString());
        CHECK(query.startsWith(QStringLiteral("element 7, node 11")));
        CHECK(query.contains(QStringLiteral("Centroid: σx = 100, σy = 0, τxy = 0, σz = 0")));
        CHECK(linesStartingWith(query, QStringLiteral("node ")) == 8);
        CHECK(query.contains(QStringLiteral("node 11: σx = 1, σy = 0, τxy = 0, σz = 0")));
        // The mid-edge nodes too.
        CHECK(query.contains(QStringLiteral("node 18: σx = 8, σy = 0, τxy = 0, σz = 0")));
    }
    SECTION("Tet10")
    {
        const auto result = analysisOf(resultOf(c::ElementType::Tet10));
        const auto prepared = fem::app::prepareResult(result, 0, ResultQuantity::Sxx);
        REQUIRE(prepared->solidScene);
        fem::app::AnnotationInput in;
        in.result = result.get();
        in.fields = &prepared->fields;
        in.shape = prepared->shape.get();
        in.field = &prepared->field;
        in.settings.quantity = ResultQuantity::Sxx;
        in.settings.averaging = c::Averaging::Element;
        in.solidCorners = &prepared->solidScene->corners();
        in.solidField = &prepared->solidField;
        in.solidQuery = fem::render::SolidPick{
            .element = 0, .corner = 0, .node = 0, .point = Eigen::Vector3d::Zero()};
        const QString query = queryOf(fem::app::annotationsFor(in));
        INFO(query.toStdString());
        CHECK(query.startsWith(QStringLiteral("element 7, node 11")));
        CHECK(query.contains(QStringLiteral("σx at the nodes: 1; 2; 3; 4; 5; 6; 7; 8; 9; 10")));
        CHECK(query.contains(QStringLiteral("Centroid: σx = 100, σy = 0, σz = 0")));
        CHECK(linesStartingWith(query, QStringLiteral("node ")) == 10);
        CHECK(query.contains(
            QStringLiteral("node 20: σx = 10, σy = 0, σz = 0, τxy = 0, τyz = 0, τzx = 0")));
    }
}

TEST_CASE("REQ-028-21: the stress tables list all the nodes of quadratic elements",
          "[quadratic][quadratic_ui]")
{
    fem::app::test::ensureWidgetsApplication();
    using Table = fem::app::ResultsModel::Table;
    fem::app::ResultsModel model;

    const auto quad = analysisOf(resultOf(c::ElementType::Quad8));
    model.setResult(quad.get(), s::UnitSystem::NewtonMetre);
    model.setTable(Table::PlaneStresses);
    // The centroid and the 8 nodes.
    REQUIRE(model.rowCount() == 9);
    CHECK(model.data(model.index(0, 1), Qt::DisplayRole).toString() == QStringLiteral("centroid"));
    CHECK(model.data(model.index(0, 2), Qt::DisplayRole).toDouble() == 100.0);
    CHECK(model.data(model.index(8, 0), Qt::DisplayRole).toLongLong() == 7);
    CHECK(model.data(model.index(8, 1), Qt::DisplayRole).toString() == QStringLiteral("node 18"));
    CHECK(model.data(model.index(8, 2), Qt::DisplayRole).toDouble() == 8.0);
    CHECK(model.idsOf({model.index(8, 2)}).elements == std::vector<c::ExternalId>{7});

    const auto tet = analysisOf(resultOf(c::ElementType::Tet10));
    model.setResult(tet.get(), s::UnitSystem::NewtonMetre);
    model.setTable(Table::SolidStresses);
    REQUIRE(model.rowCount() == 11);
    CHECK(model.data(model.index(10, 1), Qt::DisplayRole).toString() == QStringLiteral("node 20"));
    CHECK(model.data(model.index(10, 2), Qt::DisplayRole).toDouble() == 10.0);
    CHECK(model.data(model.index(10, 8), Qt::DisplayRole).toDouble() == 10.0); // von Mises
}
