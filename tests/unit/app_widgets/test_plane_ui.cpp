// Feature 024, T11 (REQ-024-06, 07, 10 to 14, 23): the 2D items in the
// window, on the offscreen platform: the menus, the assignment of a region,
// an edge pressure on a region edge picked in the viewport, a nodal spring
// and the plane fields in the properties panel.

#include "drafting_controller.hpp"
#include "fields.hpp"
#include "frame_document.hpp"
#include "main_window.hpp"
#include "model_controller.hpp"
#include "plane_text.hpp"
#include "property_panel.hpp"
#include "widgets_application.hpp"

#include <fem/geom/drawing.hpp>
#include <fem/render/viewport.hpp>

#include <QAction>
#include <QApplication>
#include <QDialog>
#include <QFile>
#include <QFormLayout>
#include <QKeyEvent>
#include <QLabel>
#include <QLineEdit>
#include <QMenu>
#include <QString>
#include <QStringList>
#include <QTimer>
#include <QUndoStack>

#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <array>
#include <memory>
#include <optional>
#include <utility>
#include <variant>
#include <vector>

namespace {

namespace s = fem::setup;
namespace c = fem::core;
namespace geom = fem::geom;
using fem::app::DraftingController;
using fem::app::MainWindow;
using fem::app::ModelController;
using geom::EntityId;
using geom::Vec3;

template <typename T>
T checked(const std::optional<T>& value)
{
    REQUIRE(value.has_value());
    return value.value_or(T{});
}

struct Window
{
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
        drafting = window->findChild<DraftingController*>();
        model = window->findChild<ModelController*>();
        viewport = window->findChild<fem::render::Viewport*>();
        REQUIRE(drafting != nullptr);
        REQUIRE(model != nullptr);
        REQUIRE(viewport != nullptr);
    }
};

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

// Accepts the next modal dialog as it opens.
void acceptNextDialog()
{
    auto attempt = std::make_shared<std::function<void()>>();
    *attempt = [attempt] {
        if (auto* dialog = qobject_cast<QDialog*>(QApplication::activeModalWidget())) {
            dialog->accept();
            return;
        }
        QTimer::singleShot(10, *attempt);
    };
    QTimer::singleShot(0, *attempt);
}

// The rectangle [0, 4] x [0, 2] as a region, a line and a material "steel".
struct Model
{
    EntityId region{};
    EntityId line{};
};

Model drawModel(const Window& w)
{
    geom::Drawing start;
    Model made;
    made.region = start.nextId();
    const auto side = [](const Vec3& a, const Vec3& b) {
        return geom::RegionEdge{.shape = geom::LineEntity{.start = a, .end = b}, .reversed = false};
    };
    start.apply({.removed = {},
                 .added = {{.id = made.region,
                            .shape = geom::RegionEntity{
                                .normal = Vec3::UnitZ(),
                                .loops = {{side(Vec3(0, 0, 0), Vec3(4, 0, 0)),
                                           side(Vec3(4, 0, 0), Vec3(4, 2, 0)),
                                           side(Vec3(4, 2, 0), Vec3(0, 2, 0)),
                                           side(Vec3(0, 2, 0), Vec3(0, 0, 0))}}}}}});
    made.line = fem::setup::test::addLine(start, Vec3(0, 3, 0), Vec3(4, 3, 0));
    w.drafting->restore(start, false);
    s::Document& d = w.model->documentForIds();
    fem::setup::test::added(d, s::addItem(d, s::MaterialItem{.id = {},
                                                             .data = {.name = "steel",
                                                                      .youngsModulus = 2.0e8,
                                                                      .poissonsRatio = 0.3},
                                                             .standard = {},
                                                             .grade = {},
                                                             .properties = {}}));
    return made;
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

std::vector<s::LoadItem> edgeLoadsOf(const ModelController& model)
{
    std::vector<s::LoadItem> found;
    for (const s::LoadItem& load : itemsOf<s::LoadItem>(model)) {
        if (std::holds_alternative<s::EdgeLoad>(load.action)) {
            found.push_back(load);
        }
    }
    return found;
}

void press(fem::render::Viewport& viewport, Qt::Key key)
{
    QKeyEvent event(QEvent::KeyPress, key, Qt::NoModifier);
    QCoreApplication::sendEvent(&viewport, &event);
}

// The editor of the field labelled `label` in `panel`, a line edit.
QLineEdit* lineOf(const QWidget& panel, const QString& label)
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
        QWidget* widget = field != nullptr ? field->widget() : nullptr;
        if (auto* line = qobject_cast<QLineEdit*>(widget)) {
            return line;
        }
        if (widget != nullptr) {
            if (auto* line = widget->findChild<QLineEdit*>()) {
                return line;
            }
        }
    }
    return nullptr;
}

bool hasLabel(const QWidget& panel, const QString& text)
{
    const auto labels = panel.findChildren<QLabel*>();
    return std::ranges::any_of(labels, [&](const QLabel* l) { return l->text() == text; });
}

} // namespace

TEST_CASE("the menus of 2D elasticity", "[plane][plane_ui]")
{
    const Window w;
    const QMenu* model = menuOf(*w.window, QStringLiteral("&Model"));
    actionIn(*model, QStringLiteral("Assign &Plane Regions..."));
    actionIn(*model, QStringLiteral("Pick Region or Surface &Edges"));
    const QMenu* springs = menuOf(*w.window, QStringLiteral("S&prings"));
    actionIn(*springs, QStringLiteral("&Nodal Spring..."));
    actionIn(*springs, QStringLiteral("&Edge Spring..."));
    const QMenu* loads = menuOf(*w.window, QStringLiteral("Add &load"));
    actionIn(*loads, QStringLiteral("Edge &Pressure..."));
    actionIn(*loads, QStringLiteral("Edge T&raction..."));
    actionIn(*loads, QStringLiteral("Plane Initial St&rain..."));
}

TEST_CASE("a region assigned as 2D elements, and undone", "[plane][plane_ui]")
{
    const Window w;
    const Model m = drawModel(w);
    // REQ-024-06: the region selected goes in the targets, not dropped.
    w.viewport->setDrawingSelection({m.region});
    CHECK(w.model->targetsFrom(std::vector{m.region}, {}).entities.empty());
    acceptNextDialog();
    actionIn(*menuOf(*w.window, QStringLiteral("&Model")),
             QStringLiteral("Assign &Plane Regions..."))
        ->trigger();
    auto planes = itemsOf<s::PlaneAssignmentItem>(*w.model);
    REQUIRE(planes.size() == 1);
    CHECK(planes.front().targets.entities == std::vector{m.region});
    CHECK(planes.front().data.material == "steel");
    CHECK(planes.front().data.state == c::PlaneState::PlaneStress);
    CHECK(planes.front().data.thickness == 1.0);
    CHECK(planes.front().data.quad == c::QuadFormulation::IncompatibleModes);

    // REQ-024-07: the region selected shows its 2D assignment.
    auto* panel = w.window->findChild<fem::app::PropertyPanel*>();
    REQUIRE(panel != nullptr);
    panel->showEntities({m.region});
    QCoreApplication::sendPostedEvents(nullptr, QEvent::DeferredDelete);
    CHECK(hasLabel(*panel, fem::app::planeAssignmentText()));
    CHECK(lineOf(*panel, QStringLiteral("Thickness")) != nullptr);

    w.model->undoStack()->undo();
    CHECK(itemsOf<s::PlaneAssignmentItem>(*w.model).empty());
}

TEST_CASE("an edge pressure on a region edge picked in the viewport", "[plane][plane_ui]")
{
    const Window w;
    const Model m = drawModel(w);
    actionIn(*menuOf(*w.window, QStringLiteral("Add &load")), QStringLiteral("Edge &Pressure..."))
        ->trigger();
    // No edge chosen: the pick starts.
    REQUIRE(w.viewport->regionEdgePickMode());
    emit w.viewport->regionEdgeClicked({.region = m.region, .loop = 0, .edge = 3}, false);
    // A plain click replaces; Shift adds and removes.
    emit w.viewport->regionEdgeClicked({.region = m.region, .loop = 0, .edge = 1}, false);
    emit w.viewport->regionEdgeClicked({.region = m.region, .loop = 0, .edge = 2}, true);
    emit w.viewport->regionEdgeClicked({.region = m.region, .loop = 0, .edge = 2}, true);
    acceptNextDialog();
    press(*w.viewport, Qt::Key_Return);
    CHECK_FALSE(w.viewport->regionEdgePickMode());
    const auto loads = edgeLoadsOf(*w.model);
    REQUIRE(loads.size() == 1);
    CHECK(loads.front().targets.regionEdges ==
          std::vector{s::RegionEdgeTarget{.region = m.region, .loop = 0, .edge = 1}});
    CHECK(std::get<s::EdgeLoad>(loads.front().action).kind == s::EdgeLoad::Kind::Pressure);

    // Esc cancels: nothing more.
    actionIn(*menuOf(*w.window, QStringLiteral("Add &load")), QStringLiteral("Edge T&raction..."))
        ->trigger();
    REQUIRE(w.viewport->regionEdgePickMode());
    emit w.viewport->regionEdgeClicked({.region = m.region, .loop = 0, .edge = 0}, false);
    press(*w.viewport, Qt::Key_Escape);
    CHECK_FALSE(w.viewport->regionEdgePickMode());
    CHECK(edgeLoadsOf(*w.model).size() == 1);
}

TEST_CASE("a nodal spring and an edge spring", "[plane][plane_ui]")
{
    const Window w;
    const Model m = drawModel(w);
    w.viewport->setDrawingSelection({m.line});
    acceptNextDialog();
    actionIn(*menuOf(*w.window, QStringLiteral("S&prings")), QStringLiteral("&Nodal Spring..."))
        ->trigger();
    auto springs = itemsOf<s::SpringItem>(*w.model);
    REQUIRE(springs.size() == 1);
    CHECK(springs.front().targets.entities == std::vector{m.line});
    CHECK(springs.front().targets.regionEdges.empty());

    // On edges: the fields of an edge spring.
    actionIn(*menuOf(*w.window, QStringLiteral("S&prings")), QStringLiteral("&Edge Spring..."))
        ->trigger();
    emit w.viewport->regionEdgeClicked({.region = m.region, .loop = 0, .edge = 0}, false);
    acceptNextDialog();
    press(*w.viewport, Qt::Key_Enter);
    springs = itemsOf<s::SpringItem>(*w.model);
    REQUIRE(springs.size() == 2);
    CHECK(springs.back().targets.regionEdges ==
          std::vector{s::RegionEdgeTarget{.region = m.region, .loop = 0, .edge = 0}});
    QStringList labels;
    for (const fem::app::Field& f : fem::app::fieldsOf(springs.back(), w.model->document())) {
        labels.append(f.label);
    }
    CHECK(labels ==
          QStringList{QStringLiteral("Axes"), QStringLiteral("kx"), QStringLiteral("ky")});
}

TEST_CASE("the plane fields in the properties panel", "[plane][plane_ui]")
{
    const Window w;
    const Model m = drawModel(w);
    s::PlaneAssignmentItem plane = fem::app::newPlaneAssignment(w.model->document());
    plane.targets.entities = {m.region};
    const s::ItemId id = checked(w.model->add(plane, QStringLiteral("plane")));

    // REQ-024-07: material, state, thickness and formulation.
    const s::Item* item = w.model->document().find(id);
    REQUIRE(item != nullptr);
    QStringList labels;
    for (const fem::app::Field& f : fem::app::fieldsOf(*item, w.model->document())) {
        labels.append(f.label);
    }
    // REQ-028-10: and the integration.
    CHECK(labels == QStringList{QStringLiteral("Material"), QStringLiteral("State"),
                                QStringLiteral("Thickness"), QStringLiteral("Quad formulation"),
                                QStringLiteral("Integration")});

    auto* panel = w.window->findChild<fem::app::PropertyPanel*>();
    REQUIRE(panel != nullptr);
    panel->showItem(id);
    QCoreApplication::sendPostedEvents(nullptr, QEvent::DeferredDelete);
    QLineEdit* thickness = lineOf(*panel, QStringLiteral("Thickness"));
    REQUIRE(thickness != nullptr);
    const int steps = w.model->undoStack()->count();
    thickness->setText(QStringLiteral("0.25"));
    emit thickness->editingFinished();
    const s::Item* edited = w.model->document().find(id);
    REQUIRE(edited != nullptr);
    CHECK(std::get<s::PlaneAssignmentItem>(*edited).data.thickness == 0.25);
    CHECK(w.model->undoStack()->count() == steps + 1);

    // Plane strain: no thickness.
    s::Item strain = *edited;
    std::get<s::PlaneAssignmentItem>(strain).data.state = c::PlaneState::PlaneStrain;
    labels.clear();
    for (const fem::app::Field& f : fem::app::fieldsOf(strain, w.model->document())) {
        labels.append(f.label);
    }
    CHECK_FALSE(labels.contains(QStringLiteral("Thickness")));
}

// T13 (REQ-024-23): the new texts have their pt_BR translation.
TEST_CASE("the texts of 2D elasticity are translated", "[plane][plane_ui][i18n]")
{
    QFile file(QStringLiteral(FEMAPP_SOURCE_DIR "/src/app/i18n/femapp_pt_BR.ts"));
    REQUIRE(file.open(QIODevice::ReadOnly));
    const QString ts = QString::fromUtf8(file.readAll());
    const auto body = [&](const QString& context) {
        const qsizetype start =
            ts.indexOf(QStringLiteral("<name>") + context + QStringLiteral("</name>"));
        REQUIRE(start >= 0);
        return ts.mid(start, ts.indexOf(QStringLiteral("</context>"), start) - start);
    };
    const std::array<std::pair<const char*, std::vector<const char*>>, 5> expected{{
        {"fem::app::PlaneText",
         {"Plane stress", "Plane strain", "Axisymmetric", "Incompatible modes", "Standard",
          "Edge pressure", "Edge traction", "Nodal spring", "Edge spring", "%n region edge(s)"}},
        {"fem::app::MainWindow",
         {"Assign &amp;Plane Regions...", "Pick Region or Surface &amp;Edges", "S&amp;prings",
          "Edge &amp;Pressure...", "Edge T&amp;raction..."}},
        {"fem::app::FieldText", {"State", "Thickness", "Quad formulation"}},
        {"fem::app::ResultDisplayBar", {"Averaging", "Nodal", "Element"}},
        {"fem::app::ResultsPanel", {"Plane stresses", "Spring forces"}},
    }};
    for (const auto& [context, sources] : expected) {
        const QString text = body(QString::fromLatin1(context));
        INFO(context);
        CHECK_FALSE(text.contains(QStringLiteral("type=\"unfinished\"")));
        CHECK_FALSE(text.contains(QStringLiteral("<translation></translation>")));
        for (const char* source : sources) {
            INFO(source);
            CHECK(text.contains(QStringLiteral("<source>") + QString::fromUtf8(source) +
                                QStringLiteral("</source>")));
        }
    }
}
