// Feature 021, T10 to T12 (design §5.11, §5.13): the regions in the MESH of
// the app, on the offscreen platform: the mesh of a region and a bar on its
// border, the report, the errors and Esc; the mesh fields of the
// properties of a region; the pt_BR texts.

#include "command_line_widget.hpp"
#include "drafting_controller.hpp"
#include "drawing_undo_command.hpp"
#include "fields.hpp"
#include "line_mesh_text.hpp"
#include "main_window.hpp"
#include "widgets_application.hpp"

#include <fem/geom/drawing.hpp>
#include <fem/mesher/drawing_mesher.hpp>
#include <fem/render/viewport.hpp>

#include <QCoreApplication>
#include <QElapsedTimer>
#include <QFile>
#include <QLabel>
#include <QPlainTextEdit>
#include <QRegularExpression>
#include <QString>
#include <QStringList>
#include <QUndoStack>

#include <catch2/catch_test_macros.hpp>

#include <array>
#include <functional>
#include <initializer_list>
#include <memory>
#include <optional>
#include <utility>
#include <variant>
#include <vector>

namespace {

namespace geom = fem::geom;
using fem::app::DraftingController;
using fem::app::MainWindow;
using geom::EntityId;
using geom::Vec3;

struct Window
{
    std::unique_ptr<MainWindow> window;
    DraftingController* drafting = nullptr;
    fem::render::Viewport* viewport = nullptr;
    int nodes = -1;
    int elements = -1;

    Window()
    {
        fem::app::test::ensureWidgetsApplication();
        qputenv("FEM_RHI_BACKEND", "null");
        window = std::make_unique<MainWindow>();
        drafting = window->findChild<DraftingController*>();
        viewport = window->findChild<fem::render::Viewport*>();
        REQUIRE(drafting != nullptr);
        REQUIRE(viewport != nullptr);
        QObject::connect(drafting, &DraftingController::meshGenerated, drafting,
                         [this](int n, int e, int /*groups*/) {
                             nodes = n;
                             elements = e;
                         });
    }

    [[nodiscard]] QString history() const
    {
        const auto* line = window->findChild<fem::app::CommandLineWidget*>();
        REQUIRE(line != nullptr);
        const auto* text = line->findChild<QPlainTextEdit*>();
        REQUIRE(text != nullptr);
        return text->toPlainText();
    }

    void type(std::initializer_list<const char*> lines) const
    {
        for (const char* line : lines) {
            drafting->enterText(QString::fromLatin1(line));
        }
    }

    [[nodiscard]] EntityId last() const
    {
        const auto entities = drafting->drawing().entities();
        REQUIRE_FALSE(entities.empty());
        return entities.back().id;
    }

    // REGION of the entities of `ids`; the region made.
    [[nodiscard]] EntityId region(const std::vector<EntityId>& ids) const
    {
        viewport->setDrawingSelection(ids);
        type({"REGION"});
        if (drafting->isCommandActive()) {
            type({""});
        }
        REQUIRE_FALSE(drafting->isCommandActive());
        const geom::Entity* made = drafting->drawing().find(last());
        REQUIRE(made != nullptr);
        REQUIRE(geom::isRegion(*made));
        return made->id;
    }

    // Processes events until `done` (at most `ms`).
    static bool waitUntil(const std::function<bool()>& done, int ms = 60000)
    {
        QElapsedTimer timer;
        timer.start();
        while (!done() && timer.elapsed() < ms) {
            QCoreApplication::processEvents(QEventLoop::AllEvents, 20);
        }
        return done();
    }

    void push(geom::DrawingEdit edit) const
    {
        // NOLINTNEXTLINE(cppcoreguidelines-owning-memory): the stack takes it.
        drafting->undoStack()->push(new fem::app::DrawingUndoCommand(
            drafting->editableDrawing(), std::move(edit), QStringLiteral("edit"), false));
    }
};

const fem::app::EntityField* fieldOf(const std::vector<fem::app::EntityField>& fields,
                                     const QString& label)
{
    for (const auto& field : fields) {
        if (field.label == label) {
            return &field;
        }
    }
    return nullptr;
}

} // namespace

// T10 (REQ-021-19, REQ-021-17): MESH meshes a region and the bar on its
// top side as one mesh; the report tells the elements by type and the
// region; no "regions ignored" warning.
TEST_CASE("MESH meshes the regions with the bars", "[app][region][mesh]")
{
    const Window w;
    w.type({"RECTANG", "0,0", "4,2"});
    const EntityId region = w.region({w.last()});
    // REQ-022-15: the structured method of 021.
    w.viewport->setDrawingSelection(std::vector{region});
    w.type({"MR", "M", "S", ""});
    w.type({"LINE", "0,2", "4,2", ""});
    w.type({"MESH", "1"});
    REQUIRE(Window::waitUntil([&] { return w.elements >= 0; }));
    // 4 x 2 Quad4 and 4 Line2 on the top side, which share its 5 nodes.
    CHECK(w.elements == 12);
    CHECK(w.nodes == 15);
    const QString history = w.history();
    CHECK(history.contains(QStringLiteral("Elements: 4 Line2, 8 Quad4.")));
    CHECK(history.contains(QStringLiteral("Region %1: 4 x 2, automatic corners.")
                               .arg(static_cast<std::uint64_t>(region))));
    CHECK_FALSE(history.contains(fem::app::regionsIgnored(1)));
}

// T10 (REQ-021-18, REQ-022-03): a structured region with a hole is meshed
// free instead, and the report tells why.
TEST_CASE("MESH tells why a region is meshed free", "[app][region][mesh]")
{
    const Window w;
    geom::Drawing start;
    const EntityId id = start.nextId();
    const auto side = [](const Vec3& p, const Vec3& q) {
        return geom::RegionEdge{.shape = geom::LineEntity{.start = p, .end = q}, .reversed = false};
    };
    start.apply(
        {.removed = {},
         .added = {
             {.id = id,
              .shape = geom::RegionEntity{
                  .normal = Vec3::UnitZ(),
                  .loops = {{side(Vec3(0, 0, 0), Vec3(4, 0, 0)), side(Vec3(4, 0, 0), Vec3(4, 2, 0)),
                             side(Vec3(4, 2, 0), Vec3(0, 2, 0)),
                             side(Vec3(0, 2, 0), Vec3(0, 0, 0))},
                            {geom::RegionEdge{
                                .shape = geom::CircleEntity{.center = Vec3(2, 1, 0), .radius = 0.5},
                                .reversed = true}}}}}}});
    w.drafting->restore(start, false);
    w.viewport->setDrawingSelection(std::vector{id});
    w.type({"MR", "M", "S", ""});
    w.type({"MESH", "0.5"});
    REQUIRE(Window::waitUntil([&] { return w.elements >= 0; }));
    CHECK(w.elements > 0);
    const QString history = w.history();
    CHECK(history.contains(
        QStringLiteral("Region %1 meshed free: it has holes (a structured mesh needs one loop).")
            .arg(static_cast<std::uint64_t>(id))));
    CHECK(
        history.contains(QStringLiteral("Region %1: free, ").arg(static_cast<std::uint64_t>(id))));
}

// T10 (REQ-G-05): Esc stops a MESH that runs; the mesh shown stays.
TEST_CASE("Esc cancels a running MESH", "[app][region][mesh]")
{
    const Window w;
    w.type({"RECTANG", "0,0", "4,2"});
    static_cast<void>(w.region({w.last()}));
    // Two million elements: long enough to be stopped.
    w.type({"MESH", "0.002"});
    w.drafting->escape();
    const QString cancelled =
        fem::app::meshErrorLines({.kind = fem::mesher::DrawingMeshError::Kind::Cancelled,
                                  .lines = {},
                                  .conflicts = {},
                                  .leftOut = {}})
            .front();
    REQUIRE(Window::waitUntil([&] { return w.history().contains(cancelled) || w.elements >= 0; }));
    CHECK(w.history().contains(fem::app::meshCancelling()));
    CHECK(w.history().contains(cancelled));
    CHECK(w.elements == -1);
}

// T10 (REQ-021-20, 22): MESHREGION in the window: each option applied is
// one undo step, undone and redone.
TEST_CASE("MESHREGION sets the options one undo step each", "[app][region][meshregion]")
{
    const Window w;
    w.type({"RECTANG", "0,0", "4,2"});
    const EntityId region = w.region({w.last()});
    const geom::Drawing& drawing = w.drafting->drawing();
    const auto options = [&]() -> const geom::RegionMeshOptions& {
        return std::get<geom::RegionEntity>(drawing.find(region)->shape).mesh;
    };
    auto* undo = w.drafting->undoStack();
    const int steps = undo->count();
    w.viewport->setDrawingSelection(std::vector{region});
    w.type({"MR", "T", "T"});
    CHECK(options().element == geom::RegionElement::Tri);
    w.type({"D", "3", "2"});
    REQUIRE(options().divisions.has_value());
    CHECK(options().divisions == std::array<int, 2>{3, 2});
    w.type({""});
    CHECK_FALSE(w.drafting->isCommandActive());
    CHECK(undo->count() == steps + 2);
    undo->undo();
    CHECK_FALSE(options().divisions.has_value());
    CHECK(options().element == geom::RegionElement::Tri);
    undo->undo();
    CHECK(options().element == geom::RegionElement::Quad);
    undo->redo();
    CHECK(options().element == geom::RegionElement::Tri);
}

// T11 (REQ-021-21): the mesh fields of a region; the divisions typed and
// the element chosen, each one undo step; several regions: the common
// values, empty when they differ.
TEST_CASE("the mesh fields of a region", "[app][region][properties]")
{
    const Window w;
    w.type({"RECTANG", "0,0", "4,2"});
    const EntityId a = w.region({w.last()});
    w.type({"RECTANG", "10,0", "14,2"});
    const EntityId b = w.region({w.last()});
    const geom::Drawing& drawing = w.drafting->drawing();
    const std::vector one{a};

    auto fields = fem::app::entityFieldsOf(drawing, one);
    // REQ-022-16: free by default, the size Auto; the divisions only shown.
    const fem::app::EntityField* method = fieldOf(fields, QStringLiteral("Mesh method"));
    REQUIRE(method != nullptr);
    CHECK(method->current == 0);
    CHECK(fieldOf(fields, QStringLiteral("Mesh size"))->text == QStringLiteral("Auto"));
    CHECK(fieldOf(fields, QStringLiteral("Mesh divisions"))->role ==
          fem::app::EntityFieldRole::Data);
    auto* undo = w.drafting->undoStack();
    const int start = undo->count();
    auto structured = fem::app::entityChoiceEdit(drawing, one, *method, 1);
    REQUIRE(structured);
    w.push(std::move(structured).value_or(geom::DrawingEdit{}));
    CHECK(undo->count() == start + 1);
    CHECK(std::get<geom::RegionEntity>(drawing.find(a)->shape).mesh.method ==
          geom::RegionMethod::Structured);
    // The size: invalid refused, a length, then Auto.
    CHECK_FALSE(fem::app::regionSizeEdit(drawing, one, QStringLiteral("0")));
    CHECK_FALSE(fem::app::regionSizeEdit(drawing, one, QStringLiteral("big")));
    auto size = fem::app::regionSizeEdit(drawing, one, QStringLiteral("0.25"));
    REQUIRE(size);
    w.push(std::move(size).value_or(geom::DrawingEdit{}));
    CHECK(std::get<geom::RegionEntity>(drawing.find(a)->shape).mesh.size == 0.25);
    fields = fem::app::entityFieldsOf(drawing, one);
    CHECK(fieldOf(fields, QStringLiteral("Mesh size"))->text == QStringLiteral("0.25"));
    auto automatic = fem::app::regionSizeEdit(drawing, one, QStringLiteral("Auto"));
    REQUIRE(automatic);
    w.push(std::move(automatic).value_or(geom::DrawingEdit{}));
    CHECK_FALSE(std::get<geom::RegionEntity>(drawing.find(a)->shape).mesh.size.has_value());

    fields = fem::app::entityFieldsOf(drawing, one);
    REQUIRE(fieldOf(fields, QStringLiteral("Mesh corners")) != nullptr);
    CHECK(fieldOf(fields, QStringLiteral("Mesh corners"))->text == QStringLiteral("Auto (4)"));
    CHECK(fieldOf(fields, QStringLiteral("Mesh divisions"))->text == QStringLiteral("Auto"));
    CHECK(fieldOf(fields, QStringLiteral("Mesh divisions"))->role ==
          fem::app::EntityFieldRole::MeshDivisions);
    const fem::app::EntityField* element = fieldOf(fields, QStringLiteral("Mesh element"));
    REQUIRE(element != nullptr);
    CHECK(element->current == 0);
    CHECK(element->choices.size() == 2);

    // The divisions: invalid entries refused; "3 x 2" one undo step.
    CHECK_FALSE(fem::app::regionDivisionsEdit(drawing, one, QStringLiteral("0 x 2")));
    CHECK_FALSE(fem::app::regionDivisionsEdit(drawing, one, QStringLiteral("many")));
    CHECK_FALSE(fem::app::regionDivisionsEdit(drawing, one, QStringLiteral("3")));
    const int steps = undo->count();
    auto divisions = fem::app::regionDivisionsEdit(drawing, one, QStringLiteral("3 x 2"));
    REQUIRE(divisions);
    w.push(std::move(divisions).value_or(geom::DrawingEdit{}));
    CHECK(undo->count() == steps + 1);
    const auto& options = std::get<geom::RegionEntity>(drawing.find(a)->shape).mesh;
    REQUIRE(options.divisions.has_value());
    // NOLINTNEXTLINE(bugprone-unchecked-optional-access): checked by a REQUIRE.
    CHECK(*options.divisions == std::array<int, 2>{3, 2});
    fields = fem::app::entityFieldsOf(drawing, one);
    CHECK(fieldOf(fields, QStringLiteral("Mesh divisions"))->text == QStringLiteral("3 × 2"));
    // The same again changes nothing.
    auto same = fem::app::regionDivisionsEdit(drawing, one, QStringLiteral("3,2"));
    REQUIRE(same);
    CHECK(same.value_or(geom::DrawingEdit{}).empty());

    // The element: Tri, one undo step, undone.
    element = fieldOf(fields, QStringLiteral("Mesh element"));
    REQUIRE(element != nullptr);
    auto tri = fem::app::entityChoiceEdit(drawing, one, *element, 1);
    REQUIRE(tri);
    w.push(std::move(tri).value_or(geom::DrawingEdit{}));
    CHECK(std::get<geom::RegionEntity>(drawing.find(a)->shape).mesh.element ==
          geom::RegionElement::Tri);
    undo->undo();
    CHECK(std::get<geom::RegionEntity>(drawing.find(a)->shape).mesh.element ==
          geom::RegionElement::Quad);

    // Two regions that differ: empty divisions; "Auto" for both.
    const std::vector both{a, b};
    fields = fem::app::entityFieldsOf(drawing, both);
    CHECK(fieldOf(fields, QStringLiteral("Mesh divisions"))->text.isEmpty());
    CHECK(fieldOf(fields, QStringLiteral("Mesh element"))->current == 0);
    auto bothAuto = fem::app::regionDivisionsEdit(drawing, both, QStringLiteral("Auto"));
    REQUIRE(bothAuto);
    w.push(std::move(bothAuto).value_or(geom::DrawingEdit{}));
    fields = fem::app::entityFieldsOf(drawing, both);
    CHECK(fieldOf(fields, QStringLiteral("Mesh divisions"))->text == QStringLiteral("Auto"));
}

// T12 (REQ-021-24): every message of the contexts of the MESH texts and of
// the fields has its pt_BR translation.
TEST_CASE("the texts of the region mesh are translated", "[app][region][i18n]")
{
    QFile file(QStringLiteral(FEMAPP_SOURCE_DIR "/src/app/i18n/femapp_pt_BR.ts"));
    REQUIRE(file.open(QIODevice::ReadOnly));
    const QString ts = QString::fromUtf8(file.readAll());
    for (const QString& context :
         {QStringLiteral("fem::app::LineMeshText"), QStringLiteral("fem::app::FieldText")}) {
        const qsizetype start =
            ts.indexOf(QStringLiteral("<name>") + context + QStringLiteral("</name>"));
        REQUIRE(start >= 0);
        const QString body = ts.mid(start, ts.indexOf(QStringLiteral("</context>"), start) - start);
        INFO(context.toStdString());
        CHECK_FALSE(body.contains(QStringLiteral("type=\"unfinished\"")));
        CHECK_FALSE(body.contains(QStringLiteral("<translation></translation>")));
        // The new texts of 021 are there.
        if (context.endsWith(QStringLiteral("LineMeshText"))) {
            CHECK(body.contains(QStringLiteral("Cancelling the mesh...")));
            CHECK(body.contains(QStringLiteral("Elements: %1.")));
            // 022.
            CHECK(body.contains(QStringLiteral("Region %1 meshed free: %2.")));
        } else {
            CHECK(body.contains(QStringLiteral("Mesh divisions")));
            CHECK(body.contains(QStringLiteral("Mesh method")));
        }
    }
    // The MESHREGION texts of the DraftingController.
    const qsizetype start = ts.indexOf(QStringLiteral("<name>fem::app::DraftingController</name>"));
    REQUIRE(start >= 0);
    const QString body = ts.mid(start, ts.indexOf(QStringLiteral("</context>"), start) - start);
    for (const QString& source :
         {QStringLiteral("Select regions"), QStringLiteral("Pick corner 4 &lt;three corners&gt;"),
          QStringLiteral("Corners (C)"), QStringLiteral("Requires a whole number of 1 or more."),
          QStringLiteral("Structured (S)"), QStringLiteral("Requires a number greater than 0.")}) {
        CHECK(body.contains(QStringLiteral("<source>") + source + QStringLiteral("</source>")));
    }
}
