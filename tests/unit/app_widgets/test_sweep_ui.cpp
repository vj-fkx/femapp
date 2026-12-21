// Feature 026: solids and their faces in the window (REQ-026-18 to 25).

#include "command_line_widget.hpp"
#include "drafting_controller.hpp"
#include "frame_document.hpp"
#include "main_window.hpp"
#include "model_controller.hpp"
#include "model_tree.hpp"
#include "solid_text.hpp"
#include "widgets_application.hpp"

#include <fem/core/mesh_builder.hpp>
#include <fem/core/mesh_surface.hpp>
#include <fem/geom/drawing.hpp>
#include <fem/geom/solid.hpp>
#include <fem/mesher/line_mesher.hpp>
#include <fem/render/camera.hpp>
#include <fem/render/mesh_scene.hpp>
#include <fem/render/solid_face_pick.hpp>
#include <fem/render/viewport.hpp>
#include <fem/setup/editing.hpp>

#include <QAction>
#include <QApplication>
#include <QDateTime>
#include <QDialog>
#include <QEventLoop>
#include <QFile>
#include <QKeyEvent>
#include <QLabel>
#include <QMenu>
#include <QMouseEvent>
#include <QPlainTextEdit>
#include <QString>
#include <QStringList>
#include <QTemporaryDir>
#include <QTimer>
#include <QTreeView>
#include <QUndoStack>

#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <functional>
#include <initializer_list>
#include <memory>
#include <optional>
#include <utility>
#include <variant>
#include <vector>

namespace sweep_ui {
namespace {

namespace c = fem::core;
namespace geom = fem::geom;
namespace s = fem::setup;
using fem::app::DraftingController;
using fem::app::MainWindow;
using fem::app::ModelController;
using geom::EntityId;

// The box [0, 4] x [0, 2] x [0, 2] of the tests, its ends along `axis`.
constexpr std::array<double, 3> kSize{4.0, 2.0, 2.0};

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
        s::Document& d = model->documentForIds();
        s::test::added(d, s::addItem(d, s::MaterialItem{.id = {},
                                                        .data = {.name = "steel",
                                                                 .youngsModulus = 2.0e8,
                                                                 .poissonsRatio = 0.3},
                                                        .standard = {},
                                                        .grade = {},
                                                        .properties = {}}));
    }

    void type(std::initializer_list<const char*> lines) const
    {
        for (const char* line : lines) {
            drafting->enterText(QString::fromLatin1(line));
        }
    }

    // A command on `entities`, selected before it or when it asks.
    void run(const char* command, const std::vector<EntityId>& entities,
             std::initializer_list<const char*> lines) const
    {
        viewport->setDrawingSelection(entities);
        type({command});
        if (prompt().startsWith(DraftingController::promptIdText(geom::PromptId::SelectObjects))) {
            type({""});
        }
        type(lines);
        REQUIRE_FALSE(drafting->isCommandActive());
    }

    [[nodiscard]] QString prompt() const
    {
        return window->findChild<fem::app::CommandLineWidget*>()->findChild<QLabel*>()->text();
    }

    [[nodiscard]] QString history() const
    {
        return window->findChild<fem::app::CommandLineWidget*>()
            ->findChild<QPlainTextEdit*>()
            ->toPlainText();
    }

    [[nodiscard]] EntityId last() const { return drafting->drawing().entities().back().id; }

    [[nodiscard]] EntityId box() const
    {
        type({"BOX", "0,0,0", "4,2,0", "2"});
        REQUIRE_FALSE(drafting->isCommandActive());
        return last();
    }

    // A rectangular region at y = 10, swept 1 up or not.
    [[nodiscard]] EntityId region(bool swept) const
    {
        type({"RECTANG", swept ? "0,10" : "10,10", swept ? "2,11" : "12,11"});
        run("REGION", {last()}, {});
        const EntityId id = last();
        if (swept) {
            const geom::Entity* before = drafting->drawing().find(id);
            REQUIRE(before != nullptr);
            geom::Entity after = *before;
            std::get<geom::RegionEntity>(after.shape).mesh.sweep = geom::RegionSweep{
                .kind = geom::SweepKind::Extrusion, .vector = geom::Vec3(0, 0, 1)};
            drafting->editableDrawing().apply({.removed = {*before}, .added = {after}});
        }
        return id;
    }

    [[nodiscard]] const geom::SolidEntity& solid(EntityId id) const
    {
        const geom::Entity* entity = drafting->drawing().find(id);
        REQUIRE(entity != nullptr);
        REQUIRE(geom::isSolid(*entity));
        return std::get<geom::SolidEntity>(entity->shape);
    }
};

// Gives the file to export to.
class ExportTo : public fem::app::ProjectPrompts
{
public:
    explicit ExportTo(QString path)
        : m_path(std::move(path))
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
    QString exportPath(QWidget* /*parent*/, const QString& /*suggested*/) override
    {
        return m_path;
    }
    QString openPath(QWidget* /*parent*/) override { return {}; }
    std::optional<Target> savePath(QWidget* /*parent*/, const QString& /*suggested*/,
                                   fem::io::ProjectFormat /*format*/) override
    {
        return std::nullopt;
    }
    QString cadImportPath(QWidget* /*parent*/) override { return {}; }
    QString cadExportPath(QWidget* /*parent*/, const QString& /*suggested*/) override { return {}; }
    std::optional<bool> askExportSelection(QWidget* /*parent*/, int /*count*/) override
    {
        return std::nullopt;
    }

private:
    QString m_path;
};

// The only face of the solid with all of its points at `value` along `axis`;
// -1 without one.
int faceAt(const geom::SolidEntity& solid, int axis, double value)
{
    for (int f = 0; f < 64; ++f) {
        const auto points = fem::render::solidFaceTriangles(solid, f);
        if (!points.empty() && std::ranges::all_of(points, [&](const Eigen::Vector3d& p) {
                return std::abs(p(axis) - value) < 1e-9;
            })) {
            return f;
        }
    }
    return -1;
}

// The box as nx Hex8 along x, with the map to the faces of the solid `id`, as
// MESH gives it (or without: an imported mesh).
void mesh(const Window& w, EntityId id, int nx, bool withMap = true)
{
    c::MeshBuilder builder;
    const auto node = [nx](int i, int j, int k) {
        return c::ExternalId{1 + i + ((nx + 1) * (j + (2 * k)))};
    };
    for (int k = 0; k < 2; ++k) {
        for (int j = 0; j < 2; ++j) {
            for (int i = 0; i <= nx; ++i) {
                REQUIRE(builder
                            .addNode(node(i, j, k),
                                     Eigen::Vector3d(kSize[0] * i / nx, kSize[1] * j, kSize[2] * k))
                            .has_value());
            }
        }
    }
    for (int i = 0; i < nx; ++i) {
        const std::array<c::ExternalId, 8> nodes{
            node(i, 0, 0), node(i + 1, 0, 0), node(i + 1, 1, 0), node(i, 1, 0),
            node(i, 0, 1), node(i + 1, 0, 1), node(i + 1, 1, 1), node(i, 1, 1)};
        REQUIRE(builder.addElement(c::ElementType::Hex8, 1 + i, nodes).has_value());
    }
    auto built = builder.build();
    REQUIRE(built.has_value());
    const auto shared = std::make_shared<const c::Mesh>(std::move(*built));
    auto map = std::make_shared<fem::mesher::LineMeshMap>();
    map->elements.assign(static_cast<std::size_t>(nx), {.entity = id});
    map->nodes.resize(static_cast<std::size_t>(shared->nodeCount()));
    for (int axis = 0; axis < 3; ++axis) {
        for (const double value : {0.0, kSize.at(static_cast<std::size_t>(axis))}) {
            fem::mesher::SolidFaceOrigin origin{.solid = id,
                                                .face = faceAt(w.solid(id), axis, value)};
            for (const c::SurfaceFace& f : c::extractSurface(*shared).faces3d) {
                const c::FaceRef ref{.element = f.element, .face = f.face};
                if (std::ranges::all_of(c::faceNodes(*shared, ref), [&](c::NodeIndex n) {
                        return shared->nodeCoordinates(n)(axis) == value;
                    })) {
                    origin.faces.push_back(ref);
                }
            }
            map->solidFaces.push_back(std::move(origin));
        }
    }
    const auto scene = fem::render::buildMeshScene(shared);
    if (withMap) {
        w.model->meshGenerated(scene, map, w.drafting->drawing().geometryRevision());
    } else {
        w.model->meshImported(scene);
    }
    w.viewport->setScene(scene);
    REQUIRE(w.model->meshHasSolids());
}

// The outer face of element `e` of the current mesh at `value` along `axis`.
c::FaceRef elementFace(const Window& w, int e, int axis, double value)
{
    const c::Mesh& of = *w.model->mesh().mesh;
    for (const c::SurfaceFace& f : c::extractSurface(of).faces3d) {
        const c::FaceRef ref{.element = f.element, .face = f.face};
        if (f.element == e && std::ranges::all_of(c::faceNodes(of, ref), [&](c::NodeIndex n) {
                return of.nodeCoordinates(n)(axis) == value;
            })) {
            return ref;
        }
    }
    FAIL("no such element face");
    return {};
}

void trigger(const Window& w, const QString& menu, const QString& action)
{
    for (const QMenu* m : w.window->findChildren<QMenu*>()) {
        if (m->title() != menu) {
            continue;
        }
        for (QAction* a : m->actions()) {
            if (a->text() == action) {
                a->trigger();
                return;
            }
        }
    }
    FAIL("no action " << action.toStdString());
}

// Accepts the next modal dialog; its labels go to `labels`.
void acceptNextDialog(const std::shared_ptr<QStringList>& labels = nullptr)
{
    auto attempt = std::make_shared<std::function<void()>>();
    *attempt = [attempt, labels] {
        if (auto* dialog = qobject_cast<QDialog*>(QApplication::activeModalWidget())) {
            if (labels) {
                for (const QLabel* label : dialog->findChildren<QLabel*>()) {
                    labels->append(label->text());
                }
            }
            dialog->accept();
            return;
        }
        QTimer::singleShot(10, *attempt);
    };
    QTimer::singleShot(0, *attempt);
}

void press(const Window& w, Qt::Key key)
{
    QKeyEvent event(QEvent::KeyPress, key, Qt::NoModifier);
    QCoreApplication::sendEvent(w.viewport, &event);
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

void clickSolid(const Window& w, EntityId solid, int face, bool additive = false)
{
    emit w.viewport->solidFaceClicked(static_cast<quint64>(solid), face, additive);
}

// A pressure put on `faces` of the solid.
void pressureOn(const Window& w, EntityId solid, const std::vector<int>& faces)
{
    const std::size_t before = itemsOf<s::LoadItem>(*w.model).size();
    trigger(w, QStringLiteral("&Model"), QStringLiteral("Pick Mesh &Faces"));
    REQUIRE(w.viewport->facePickMode());
    for (const int f : faces) {
        clickSolid(w, solid, f, true);
    }
    press(w, Qt::Key_Return);
    REQUIRE_FALSE(w.viewport->facePickMode());
    acceptNextDialog();
    trigger(w, QStringLiteral("Add &load"), QStringLiteral("&Face Pressure..."));
    REQUIRE(itemsOf<s::LoadItem>(*w.model).size() == before + 1);
}

std::vector<s::SolidFaceTarget> facesOfLoad(const Window& w, std::size_t k = 0)
{
    const auto loads = itemsOf<s::LoadItem>(*w.model);
    REQUIRE(loads.size() > k);
    return loads.at(k).targets.solidFaces;
}

void click(const Window& w, Qt::KeyboardModifiers modifiers = Qt::NoModifier)
{
    const QPointF at(w.viewport->width() / 2.0, w.viewport->height() / 2.0);
    for (const QEvent::Type type : {QEvent::MouseButtonPress, QEvent::MouseButtonRelease}) {
        QMouseEvent event(type, at, at, Qt::LeftButton,
                          type == QEvent::MouseButtonPress ? Qt::LeftButton : Qt::NoButton,
                          modifiers);
        QCoreApplication::sendEvent(w.viewport, &event);
    }
}

} // namespace

// REQ-026-21, 22: the faces of a solid are targets before any mesh.
TEST_CASE("a pressure on faces of a solid without a mesh", "[app][sweep][sweep_ui]")
{
    const Window w;
    // Nothing to pick: told, and no pick.
    trigger(w, QStringLiteral("&Model"), QStringLiteral("Pick Mesh &Faces"));
    CHECK_FALSE(w.viewport->facePickMode());

    const EntityId box = w.box();
    const int top = faceAt(w.solid(box), 2, 2.0);
    const int bottom = faceAt(w.solid(box), 2, 0.0);
    const int left = faceAt(w.solid(box), 0, 0.0);
    // No face chosen: the command starts the pick.
    trigger(w, QStringLiteral("Add &load"), QStringLiteral("&Face Pressure..."));
    REQUIRE(w.viewport->facePickMode());
    CHECK(w.viewport->faceHighlightTriangles() == 0);
    clickSolid(w, box, bottom);
    CHECK(w.viewport->faceHighlightTriangles() == 2);
    // A plain click replaces, Shift adds and removes.
    clickSolid(w, box, top);
    CHECK(w.viewport->faceHighlightTriangles() == 2);
    clickSolid(w, box, left, true);
    CHECK(w.viewport->faceHighlightTriangles() == 4);
    clickSolid(w, box, bottom, true);
    clickSolid(w, box, bottom, true);
    // No such face: nothing.
    clickSolid(w, box, 6, true);
    CHECK(w.viewport->faceHighlightTriangles() == 4);

    const auto labels = std::make_shared<QStringList>();
    acceptNextDialog(labels);
    press(w, Qt::Key_Return);
    const auto loads = itemsOf<s::LoadItem>(*w.model);
    REQUIRE(loads.size() == 1);
    CHECK(
        loads.front().targets.solidFaces ==
        std::vector<s::SolidFaceTarget>{{.solid = box, .face = top}, {.solid = box, .face = left}});
    CHECK(loads.front().targets.faces.empty());
    CHECK(loads.front().targets.entities.empty());
    CHECK(labels->contains(QStringLiteral("%1 chosen").arg(fem::app::facesText(2, 0))));
    CHECK(fem::app::facesText(2, 0) != fem::app::facesText(0, 2));
    // They went to the load; Esc drops the next choice.
    CHECK(w.viewport->faceHighlightTriangles() == 0);
    trigger(w, QStringLiteral("&Model"), QStringLiteral("Pick Mesh &Faces"));
    clickSolid(w, box, top);
    press(w, Qt::Key_Escape);
    CHECK(w.viewport->faceHighlightTriangles() == 0);

    // REQ-019-15 for a face: the solid has something assigned.
    CHECK(w.model->hasAssignment(box));
}

// REQ-026-21, 22: on the mesh of the drawing a click takes the whole face of
// the solid, which outlives the mesh.
TEST_CASE("an element face of a solid chooses the face of the solid", "[app][sweep][sweep_ui]")
{
    const Window w;
    const EntityId box = w.box();
    const int top = faceAt(w.solid(box), 2, 2.0);
    const int front = faceAt(w.solid(box), 1, 0.0);
    mesh(w, box, 3);
    trigger(w, QStringLiteral("&Model"), QStringLiteral("Pick Mesh &Faces"));
    REQUIRE(w.viewport->facePickMode());
    emit w.viewport->faceClicked(elementFace(w, 1, 2, 2.0), false);
    // The three quads of the top.
    CHECK(w.viewport->faceHighlightTriangles() == 6);
    // Another element of the same face takes it away with Shift.
    emit w.viewport->faceClicked(elementFace(w, 2, 2, 2.0), true);
    CHECK(w.viewport->faceHighlightTriangles() == 0);
    emit w.viewport->faceClicked(elementFace(w, 0, 2, 2.0), true);
    emit w.viewport->faceClicked(elementFace(w, 2, 1, 0.0), true);
    CHECK(w.viewport->faceHighlightTriangles() == 12);
    press(w, Qt::Key_Return);

    // A mesh of another size: the same faces, on it.
    mesh(w, box, 5);
    CHECK(w.viewport->faceHighlightTriangles() == 20);
    acceptNextDialog();
    trigger(w, QStringLiteral("&Supports"), QStringLiteral("&Fixed..."));
    const auto supports = itemsOf<s::SupportItem>(*w.model);
    REQUIRE(supports.size() == 1);
    CHECK(supports.front().targets.solidFaces ==
          std::vector<s::SolidFaceTarget>{{.solid = box, .face = top},
                                          {.solid = box, .face = front}});
    CHECK(supports.front().targets.faces.empty());
}

// REQ-025-09: the faces of an imported mesh are element faces, as before, and
// do not outlive it.
TEST_CASE("the faces of an imported mesh stay element faces", "[app][sweep][sweep_ui]")
{
    const Window w;
    const EntityId box = w.box();
    mesh(w, box, 2, false);
    trigger(w, QStringLiteral("&Model"), QStringLiteral("Pick Mesh &Faces"));
    emit w.viewport->faceClicked(elementFace(w, 0, 2, 2.0), false);
    CHECK(w.viewport->faceHighlightTriangles() == 2);
    // Both kinds at once.
    clickSolid(w, box, faceAt(w.solid(box), 0, 0.0), true);
    CHECK(w.viewport->faceHighlightTriangles() == 4);
    press(w, Qt::Key_Return);
    mesh(w, box, 4, false);
    CHECK(w.viewport->faceHighlightTriangles() == 2);
}

// REQ-026-21: the clicks of the mouse, on the drawing and on the mesh.
TEST_CASE("a click takes the nearest of the mesh and the solids", "[app][sweep][sweep_ui]")
{
    const Window w;
    const EntityId box = w.box();
    int solids = 0;
    int elements = 0;
    int face = -1;
    bool additive = false;
    QObject::connect(w.viewport, &fem::render::Viewport::solidFaceClicked, w.viewport,
                     [&](quint64 /*solid*/, int f, bool add) {
                         ++solids;
                         face = f;
                         additive = add;
                     });
    QObject::connect(w.viewport, &fem::render::Viewport::faceClicked, w.viewport,
                     [&](const c::FaceRef& /*f*/, bool /*add*/) { ++elements; });
    w.viewport->resize(400, 300);
    w.viewport->setStandardView(fem::render::StandardView::Top);
    w.viewport->fitAll();
    // Not picking: a click selects.
    click(w);
    CHECK(solids == 0);

    trigger(w, QStringLiteral("&Model"), QStringLiteral("Pick Mesh &Faces"));
    click(w, Qt::ShiftModifier);
    CHECK(solids == 1);
    CHECK(face == faceAt(w.solid(box), 2, 2.0));
    CHECK(additive);

    // The mesh of the box lies on it: the mesh wins.
    mesh(w, box, 3);
    click(w);
    CHECK(elements == 1);
    CHECK(solids == 1);

    // A box above: it is nearer than the mesh.
    w.type({"BOX", "0,0,5", "4,2,5", "1"});
    const EntityId above = w.last();
    w.viewport->setStandardView(fem::render::StandardView::Top);
    w.viewport->fitAll();
    click(w);
    CHECK(elements == 1);
    CHECK(solids == 2);
    CHECK(face == faceAt(w.solid(above), 2, 6.0));
}

// REQ-026-21, 23: the drawing changed after MESH.
TEST_CASE("a face chosen on a mesh out of date is the one of the solid now",
          "[app][sweep][sweep_ui]")
{
    const Window w;
    const EntityId box = w.box();
    mesh(w, box, 2);
    // Something else drawn: the solid is as it was.
    w.type({"LINE", "0,9", "4,9", ""});
    REQUIRE_FALSE(w.model->meshInStep());
    trigger(w, QStringLiteral("&Model"), QStringLiteral("Pick Mesh &Faces"));
    for (const auto& [axis, value] :
         std::array<std::pair<int, double>, 3>{{{0, 0.0}, {1, 2.0}, {2, 0.0}}}) {
        INFO("axis " << axis);
        emit w.viewport->faceClicked(elementFace(w, 0, axis, value), false);
        press(w, Qt::Key_Return);
        acceptNextDialog();
        trigger(w, QStringLiteral("&Supports"), QStringLiteral("&Fixed..."));
        const auto supports = itemsOf<s::SupportItem>(*w.model);
        REQUIRE_FALSE(supports.empty());
        const auto& faces = supports.back().targets.solidFaces;
        CHECK(std::ranges::find(faces, s::SolidFaceTarget{.solid = box,
                                                          .face = faceAt(w.solid(box), axis,
                                                                         value)}) != faces.end());
        trigger(w, QStringLiteral("&Model"), QStringLiteral("Pick Mesh &Faces"));
    }
    // The solid moved away: the mesh does not tell its faces any more.
    w.run("MOVE", {box}, {"0,0", "0,0,50"});
    emit w.viewport->faceClicked(elementFace(w, 0, 2, 2.0), false);
    CHECK(w.viewport->faceHighlightTriangles() == 0);
}

// REQ-026-20: the solids and the swept regions selected in the drawing.
TEST_CASE("the 3D items take the solids and the swept regions selected", "[app][sweep][sweep_ui]")
{
    const Window w;
    const EntityId box = w.box();
    const EntityId swept = w.region(true);
    const EntityId flat = w.region(false);
    const std::vector all{box, swept, flat};
    CHECK(w.model->targetsFrom(all, {}).entities.empty());
    CHECK(w.model->targetsFrom(all, {}, true).entities == std::vector{swept, flat});
    CHECK(w.model->targetsFrom(all, {}, false, {}, true).entities == std::vector{box, swept});

    w.viewport->setDrawingSelection(all);
    acceptNextDialog();
    trigger(w, QStringLiteral("&Model"), QStringLiteral("Assign Sol&ids..."));
    const auto solids = itemsOf<s::SolidAssignmentItem>(*w.model);
    REQUIRE(solids.size() == 1);
    CHECK(solids.front().targets.entities == std::vector{box, swept});

    acceptNextDialog();
    trigger(w, QStringLiteral("Add &load"), QStringLiteral("S&olid Initial Strain..."));
    acceptNextDialog();
    trigger(w, QStringLiteral("Add &load"), QStringLiteral("&Temperature..."));
    const auto loads = itemsOf<s::LoadItem>(*w.model);
    REQUIRE(loads.size() == 2);
    CHECK(loads[0].targets.entities == std::vector{box, swept});
    // A temperature is for the 2D elements too.
    CHECK(loads[1].targets.entities == all);
}

// REQ-026-23: the faces follow a move and a copy, in one step of the undo.
TEST_CASE("the faces assigned follow the solid", "[app][sweep][sweep_ui]")
{
    const Window w;
    const EntityId box = w.box();
    const int top = faceAt(w.solid(box), 2, 2.0);
    pressureOn(w, box, {top});
    const std::vector<s::SolidFaceTarget> original{{.solid = box, .face = top}};
    REQUIRE(facesOfLoad(w) == original);

    w.run("MOVE", {box}, {"0,0", "10,0"});
    REQUIRE(facesOfLoad(w).size() == 1);
    CHECK(facesOfLoad(w).front().solid == box);
    CHECK(facesOfLoad(w).front().face == faceAt(w.solid(box), 2, 2.0));

    const int steps = w.drafting->undoStack()->index();
    w.run("COPY", {box}, {"0,0", "0,10", ""});
    const EntityId copy = w.last();
    REQUIRE(copy != box);
    CHECK(facesOfLoad(w) ==
          std::vector<s::SolidFaceTarget>{{.solid = box, .face = top},
                                          {.solid = copy, .face = faceAt(w.solid(copy), 2, 2.0)}});
    CHECK(w.drafting->undoStack()->index() == steps + 1);
    w.drafting->undoStack()->undo();
    CHECK(facesOfLoad(w) == original);
    CHECK(w.drafting->drawing().find(copy) == nullptr);
    w.drafting->undoStack()->redo();
    CHECK(facesOfLoad(w).size() == 2);
}

// REQ-026-23: a cut keeps the faces still there and tells of the one lost.
TEST_CASE("a face cut away is told and kept as lost", "[app][sweep][sweep_ui]")
{
    const Window w;
    const EntityId box = w.box();
    const int right = faceAt(w.solid(box), 0, 4.0);
    const int bottom = faceAt(w.solid(box), 2, 0.0);
    pressureOn(w, box, {bottom, right});
    REQUIRE(facesOfLoad(w).size() == 2);

    // The box cut at x = 1, only the side of x = 0 kept.
    w.run("SLICE", {box}, {"YZ", "1,0,0", "0,1,1"});
    CHECK(std::ranges::count_if(w.drafting->drawing().entities(), geom::isSolid) == 1);
    const EntityId piece = w.last();
    const auto faces = facesOfLoad(w);
    REQUIRE(faces.size() == 2);
    CHECK(std::ranges::find(
              faces, s::SolidFaceTarget{.solid = piece, .face = faceAt(w.solid(piece), 2, 0.0)}) !=
          faces.end());
    CHECK(std::ranges::find(faces, s::SolidFaceTarget{.solid = piece, .face = s::kLostFace}) !=
          faces.end());
    CHECK(w.history().contains(QStringLiteral("no longer exist: assign them again: %1")
                                   .arg(static_cast<qulonglong>(piece))));
    w.drafting->undoStack()->undo();
    CHECK(facesOfLoad(w) == std::vector<s::SolidFaceTarget>{{.solid = box, .face = bottom},
                                                            {.solid = box, .face = right}});
}

// REQ-026-21: the item selected in the tree shows its faces.
TEST_CASE("an item in the tree highlights its faces of solids", "[app][sweep][sweep_ui]")
{
    const Window w;
    const EntityId box = w.box();
    pressureOn(w, box, {faceAt(w.solid(box), 2, 2.0), faceAt(w.solid(box), 0, 0.0)});
    CHECK(w.viewport->faceHighlightTriangles() == 0);
    const auto* tree = w.window->findChild<fem::app::ModelTree*>();
    REQUIRE(tree != nullptr);
    QTreeView* view = nullptr;
    for (QTreeView* v : w.window->findChildren<QTreeView*>()) {
        if (v->model() == tree) {
            view = v;
        }
    }
    REQUIRE(view != nullptr);
    const auto loads = itemsOf<s::LoadItem>(*w.model);
    view->setCurrentIndex(tree->indexOf(loads.front().id));
    CHECK(w.viewport->faceHighlightTriangles() == 4);
    // Two targets.
    CHECK(tree->label(loads.front()).contains(QLatin1Char('2')));
    // Another item, without faces.
    view->setCurrentIndex(tree->indexOf(itemsOf<s::MaterialItem>(*w.model).front().id));
    CHECK(w.viewport->faceHighlightTriangles() == 0);
}

// REQ-026-27: the faces with something assigned go with the mesh to the file.
TEST_CASE("the VTU has the faces assigned as surface cells", "[app][sweep][sweep_ui]")
{
    const QTemporaryDir dir;
    REQUIRE(dir.isValid());
    const Window w;
    const QString path = dir.filePath(QStringLiteral("box.vtu"));
    w.window->setProjectPrompts(std::make_unique<ExportTo>(path));
    const EntityId box = w.box();
    pressureOn(w, box, {faceAt(w.solid(box), 2, 2.0)});
    mesh(w, box, 3);
    bool exported = false;
    QEventLoop loop;
    QObject::connect(w.window.get(), &MainWindow::vtuExported, &loop, [&] {
        exported = true;
        loop.quit();
    });
    QObject::connect(w.window.get(), &MainWindow::projectFailed, &loop, &QEventLoop::quit);
    QTimer::singleShot(60000, &loop, &QEventLoop::quit);
    w.window->exportVtu();
    loop.exec();
    REQUIRE(exported);
    QFile file(path);
    REQUIRE(file.open(QIODevice::ReadOnly));
    // Three hexahedra, and the three quads of the top.
    CHECK(file.readAll().contains("NumberOfCells=\"6\""));
}

// REQ-026-18: the menu actions start their commands.
TEST_CASE("the menu starts MESHSOLID and MESHSWEEP", "[app][sweep][sweep_ui]")
{
    const Window w;
    trigger(w, QStringLiteral("&Tools"), QStringLiteral("Solid &Mesh Options"));
    CHECK(w.drafting->isCommandActive());
    CHECK(w.prompt().startsWith(DraftingController::promptIdText(geom::PromptId::SelectSolids)));
    w.drafting->cancelCommand();
    trigger(w, QStringLiteral("&Tools"), QStringLiteral("Region S&weep"));
    CHECK(w.drafting->isCommandActive());
    CHECK(w.prompt().startsWith(DraftingController::promptIdText(geom::PromptId::SelectRegions)));
    w.drafting->cancelCommand();
}

} // namespace sweep_ui
