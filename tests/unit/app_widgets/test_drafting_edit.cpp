// Feature 017, T28 (design §4.5, §5.8, §6): AC-6. The edits of the drawing
// carry the targets of the document with them, in one undo step with the
// drawing (REQ-017-29 to 32, 37): a frame with a section, supports and a
// load on its beam; EXPLODE, JOIN and TRIM through the session; undo and
// redo back and forth; the analysis of the pieces equal to that of the
// whole bar; the project saved after the edits still at version 2
// (REQ-017-39). On the offscreen platform.

#include "command_line_widget.hpp"
#include "drafting_controller.hpp"
#include "frame_document.hpp"
#include "main_window.hpp"
#include "model_controller.hpp"
#include "widgets_application.hpp"

#include <fem/geom/commands.hpp>
#include <fem/geom/modify.hpp>
#include <fem/io/project.hpp>
#include <fem/render/viewport.hpp>
#include <fem/setup/analysis.hpp>

#include <QPlainTextEdit>
#include <QString>

#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cstddef>
#include <initializer_list>
#include <memory>
#include <stdexcept>
#include <string>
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

// What an entity is: its id, its kind and its grips.
struct EntityPrint
{
    EntityId id{};
    std::size_t kind = 0;
    std::vector<Vec3> grips;
    friend bool operator==(const EntityPrint&, const EntityPrint&) = default;
};

// What an item targets: its id and the entities.
struct ItemPrint
{
    s::ItemId id{};
    std::vector<EntityId> entities;
    friend bool operator==(const ItemPrint&, const ItemPrint&) = default;
};

struct State
{
    std::vector<EntityPrint> drawing;
    std::vector<ItemPrint> document;
    friend bool operator==(const State&, const State&) = default;
};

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
        drafting = window->findChild<DraftingController*>();
        model = window->findChild<ModelController*>();
        viewport = window->findChild<fem::render::Viewport*>();
        REQUIRE(drafting != nullptr);
        REQUIRE(model != nullptr);
        REQUIRE(viewport != nullptr);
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

    [[nodiscard]] State state() const
    {
        State state;
        for (const geom::Entity& entity : drafting->drawing().entities()) {
            EntityPrint print{.id = entity.id, .kind = entity.shape.index(), .grips = {}};
            for (const geom::Grip& grip : geom::gripsOf(entity)) {
                print.grips.push_back(grip.point);
            }
            state.drawing.push_back(std::move(print));
        }
        // An undo brings an entity back at the end: the ids say which.
        std::ranges::sort(state.drawing, {}, &EntityPrint::id);
        for (const s::Item& item : model->document().items()) {
            if (const s::Targets* targets = s::targetsOf(item)) {
                state.document.push_back({.id = s::idOf(item), .entities = targets->entities});
            }
        }
        return state;
    }

    // The entities of the item of this kind.
    template <typename T>
    [[nodiscard]] std::vector<EntityId> targetsOfKind() const
    {
        for (const s::Item& item : model->document().items()) {
            if (std::holds_alternative<T>(item)) {
                const s::Targets* targets = s::targetsOf(item);
                REQUIRE(targets != nullptr);
                return targets->entities;
            }
        }
        FAIL("no item of the kind");
        return {};
    }
};

// The displacements of the case, by the coordinates of the nodes.
std::vector<std::pair<Vec3, Vec3>> displacements(const Window& w, s::ItemId item)
{
    const s::MeshContext mesh = fem::setup::test::meshOf(w.drafting->drawing());
    const s::CaseOutcome outcome =
        s::runCase(w.model->document(), w.drafting->drawing(), mesh, item, {});
    if (!outcome.result) {
        throw std::logic_error("no result");
    }
    const auto* result = std::get_if<c::StaticResult>(&outcome.result->data);
    REQUIRE(result != nullptr);
    std::vector<std::pair<Vec3, Vec3>> nodes;
    nodes.reserve(static_cast<std::size_t>(mesh.mesh->nodeCount()));
    for (int n = 0; n < mesh.mesh->nodeCount(); ++n) {
        nodes.emplace_back(mesh.mesh->nodeCoordinates(n),
                           result->displacements[static_cast<std::size_t>(n)]);
    }
    return nodes;
}

// The same displacements at the same points, to 1e-9 of the largest.
void same(const std::vector<std::pair<Vec3, Vec3>>& a, const std::vector<std::pair<Vec3, Vec3>>& b)
{
    REQUIRE(a.size() == b.size());
    double largest = 0.0;
    for (const auto& node : b) {
        largest = std::max(largest, node.second.norm());
    }
    REQUIRE(largest > 0.0);
    for (const auto& node : a) {
        const Vec3 point = node.first;
        const auto found = std::ranges::find_if(
            b, [&point](const auto& other) { return (other.first - point).norm() <= 1e-9; });
        REQUIRE(found != b.end());
        if (found != b.end()) {
            CHECK((found->second - node.second).norm() <= 1e-9 * largest);
        }
    }
}

} // namespace

TEST_CASE("the targets follow EXPLODE, JOIN and TRIM, in one undo step with the drawing",
          "[app][drafting][window][follow]")
{
    const Window w;
    // The portal: two columns and a beam of two spans, fixed at the bases.
    geom::Drawing drawing;
    const EntityId left = fem::setup::test::addLine(drawing, Vec3(0, 0, 0), Vec3(0, 3, 0));
    const EntityId right = fem::setup::test::addLine(drawing, Vec3(4, 0, 0), Vec3(4, 3, 0));
    const EntityId beam = drawing.nextId();
    geom::DrawingEdit add;
    add.added.push_back(geom::Entity{
        .id = beam,
        .shape = geom::PolylineEntity{.vertices = {Vec3(0, 3, 0), Vec3(2, 3, 0), Vec3(4, 3, 0)}}});
    drawing.apply(add);
    const std::vector bases{fem::setup::test::addPoint(drawing, Vec3(0, 0, 0)),
                            fem::setup::test::addPoint(drawing, Vec3(4, 0, 0))};
    w.drafting->restore(drawing, false);

    s::Document& d = w.model->documentForIds();
    using fem::setup::test::added;
    using fem::setup::test::entities;
    added(d,
          s::addItem(d, s::MaterialItem{
                            .id = {},
                            .data = {.name = "steel", .youngsModulus = 2.0e8, .poissonsRatio = 0.3},
                            .standard = {},
                            .grade = {},
                            .properties = {}}));
    added(d, s::addItem(d, s::SectionItem{.id = {},
                                          .data = {.name = "bar",
                                                   .shape = c::Rectangle{.b = 0.3, .h = 0.5}}}));
    added(d, s::assign(d, s::BarAssignment{.id = {},
                                           .targets = entities({left, right, beam}),
                                           .data = {.elements = {},
                                                    .kind = c::ElementKind::Beam2D,
                                                    .material = "steel",
                                                    .section = "bar"}}));
    s::SupportItem fixed{.id = {}, .targets = entities(bases), .held = {}};
    fixed.held[static_cast<std::size_t>(c::DofType::U)] = true;
    fixed.held[static_cast<std::size_t>(c::DofType::V)] = true;
    fixed.held[static_cast<std::size_t>(c::DofType::RZ)] = true;
    added(d, s::assign(d, fixed));
    const s::ItemId loadCase = added(
        d, s::addItem(d, s::LoadCase{.id = {}, .name = "gravity", .standard = {}, .category = {}}));
    added(d, s::addItem(d, s::LoadItem{.id = {},
                                       .loadCase = loadCase,
                                       .targets = entities({beam}),
                                       .action = c::DistributedLoad{
                                           .elements = {},
                                           .startValue = Eigen::Vector3d(0.0, -10.0, 0.0),
                                           .endValue = Eigen::Vector3d(0.0, -10.0, 0.0)}}));
    const auto whole = displacements(w, loadCase);
    std::vector<State> states{w.state()};

    // EXPLODE: the beam keeps its id in the first span; the second span
    // gets the section and the load (REQ-017-29).
    w.viewport->setDrawingSelection({beam});
    w.type({"x"});
    REQUIRE_FALSE(w.drafting->isCommandActive());
    REQUIRE(w.drafting->drawing().entities().size() == 6);
    const EntityId span = w.drafting->drawing().entities().back().id;
    CHECK(w.targetsOfKind<s::BarAssignment>() == std::vector{left, right, beam, span});
    CHECK(w.targetsOfKind<s::LoadItem>() == std::vector{beam, span});
    CHECK(w.targetsOfKind<s::SupportItem>() == bases);
    // The analysis of the pieces is that of the whole bar.
    same(displacements(w, loadCase), whole);
    states.push_back(w.state());

    // JOIN: the span leaves the targets; both had the same items, so no
    // assignment is lost (REQ-017-30).
    w.viewport->setDrawingSelection({beam, span});
    w.type({"j"});
    REQUIRE_FALSE(w.drafting->isCommandActive());
    CHECK(w.drafting->drawing().find(span) == nullptr);
    CHECK(w.targetsOfKind<s::BarAssignment>() == std::vector{left, right, beam});
    CHECK(w.targetsOfKind<s::LoadItem>() == std::vector{beam});
    states.push_back(w.state());

    // Two cutting edges across the left column, then TRIM of its middle:
    // the top piece is a bar too.
    w.type({"line", "-1,1", "1,1", "", "line", "-1,2", "1,2", ""});
    states.push_back(w.state());
    w.type({"tr", ""});
    REQUIRE(w.viewport->mouseMode() == fem::render::MouseMode::PickEntity);
    emit w.viewport->entityPicked(
        static_cast<quint64>(left),
        geom::Ray{.origin = Vec3(0, 1.5, 10), .direction = -Vec3::UnitZ()});
    w.type({""});
    REQUIRE_FALSE(w.drafting->isCommandActive());
    const EntityId top = w.drafting->drawing().entities().back().id;
    const auto* piece = std::get_if<geom::LineEntity>(&w.drafting->drawing().find(top)->shape);
    REQUIRE(piece != nullptr);
    CHECK((piece->end - Vec3(0, 3, 0)).norm() <= 1e-12);
    CHECK(w.targetsOfKind<s::BarAssignment>() == std::vector{left, right, beam, top});
    states.push_back(w.state());

    // Undo and redo, three times: the drawing and the document go back and
    // forth together, step by step (REQ-017-32).
    for (int round = 0; round < 3; ++round) {
        for (std::size_t i = states.size() - 1; i > 0; --i) {
            if (i == 3) { // the two lines are two steps
                w.drafting->undo();
            }
            w.drafting->undo();
            INFO("undo to " << i - 1);
            CHECK(w.state() == states[i - 1]);
        }
        for (std::size_t i = 1; i < states.size(); ++i) {
            if (i == 3) {
                w.drafting->redo();
            }
            w.drafting->redo();
            INFO("redo to " << i);
            CHECK(w.state() == states[i]);
        }
    }

    // REQ-017-39: the project saved after the edits keeps its version.
    const std::string bytes = fem::io::writeProject(w.model->snapshot(), "test");
    REQUIRE(bytes.size() > 12);
    CHECK(static_cast<unsigned char>(bytes[8]) == fem::io::kProjectFormatVersion);
    CHECK(fem::io::readProject(bytes).has_value());
}

TEST_CASE("a JOIN of bars with other assignments warns with their ids",
          "[app][drafting][window][follow]")
{
    const Window w;
    geom::Drawing drawing;
    const EntityId a = fem::setup::test::addLine(drawing, Vec3(0, 0, 0), Vec3(2, 0, 0));
    const EntityId b = fem::setup::test::addLine(drawing, Vec3(2, 0, 0), Vec3(5, 0, 0));
    w.drafting->restore(drawing, false);
    s::Document& d = w.model->documentForIds();
    fem::setup::test::added(
        d, s::assign(d, s::BarAssignment{.id = {},
                                         .targets = fem::setup::test::entities({b}),
                                         .data = {.elements = {},
                                                  .kind = c::ElementKind::Truss2D,
                                                  .material = "steel",
                                                  .section = "bar"}}));
    w.viewport->setDrawingSelection({a, b});
    w.type({"j"});
    REQUIRE_FALSE(w.drafting->isCommandActive());
    CHECK(w.drafting->drawing().find(b) == nullptr);
    CHECK(w.targetsOfKind<s::BarAssignment>().empty());
    // The history says which lost theirs.
    CHECK(w.history().contains(QStringLiteral("assignments: %1").arg(static_cast<qulonglong>(b))));
}
