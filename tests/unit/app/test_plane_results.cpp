// Feature 024 (design §5.5; REQ-024-17 to 20, 23): the results of the 2D
// elements in the app: the quantities offered and their names, the scene
// and the values prepared, the averaging, the query, the extremes, the
// spring forces and the tables.

#include "model_controller.hpp"
#include "result_display_settings.hpp"
#include "result_view.hpp"
#include "results_model.hpp"
#include "test_application.hpp"

#include <fem/core/mesh_builder.hpp>
#include <fem/core/stability_analysis.hpp>
#include <fem/geom/drawing.hpp>
#include <fem/setup/editing.hpp>

#include <QEventLoop>
#include <QTimer>
#include <QUndoStack>

#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <memory>
#include <optional>
#include <stdexcept>
#include <utility>
#include <vector>

namespace {

namespace s = fem::setup;
namespace c = fem::core;
using fem::core::ResultQuantity;

template <typename T>
T checked(c::Expected<T> value)
{
    if (!value) {
        throw std::runtime_error(value.error().message);
    }
    return std::move(*value);
}

// Two Quad4 side by side, 1 x 1 each (nodes 1 to 6, elements 1 and 2), in
// one assignment: a constant stress xx = 1 in the first and 3 in the
// second; a spring force at node 3 (index 2).
std::shared_ptr<const c::Mesh> twoQuads()
{
    c::MeshBuilder builder;
    const std::array<Eigen::Vector3d, 6> nodes = {
        Eigen::Vector3d(0, 0, 0), Eigen::Vector3d(1, 0, 0), Eigen::Vector3d(2, 0, 0),
        Eigen::Vector3d(0, 1, 0), Eigen::Vector3d(1, 1, 0), Eigen::Vector3d(2, 1, 0)};
    for (std::size_t i = 0; i < nodes.size(); ++i) {
        (void)checked(builder.addNode(static_cast<c::ExternalId>(i + 1), nodes.at(i)));
    }
    const std::array<c::ExternalId, 4> first = {1, 2, 5, 4};
    const std::array<c::ExternalId, 4> second = {2, 3, 6, 5};
    std::vector<c::ElementHandle> quads;
    quads.push_back(checked(builder.addElement(c::ElementType::Quad4, 1, first)));
    quads.push_back(checked(builder.addElement(c::ElementType::Quad4, 2, second)));
    if (!builder.addGroup("plate", 2, quads)) {
        throw std::runtime_error("group");
    }
    return std::make_shared<const c::Mesh>(checked(builder.build()));
}

c::StaticResult planeResult(std::optional<c::PlaneState> state = c::PlaneState::PlaneStress)
{
    c::StaticResult r;
    r.mesh = twoQuads();
    const auto nodes = static_cast<std::size_t>(r.mesh->nodeCount());
    r.displacements.resize(nodes);
    for (std::size_t n = 0; n < nodes; ++n) {
        r.displacements[n] = Eigen::Vector3d(0.01 * static_cast<double>(n), 0.0, 0.0);
    }
    r.rotations.assign(nodes, Eigen::Vector3d::Zero());
    r.reactions.assign(nodes, Eigen::Vector3d::Zero());
    r.reactionMoments.assign(nodes, Eigen::Vector3d::Zero());
    const double nan = std::numeric_limits<double>::quiet_NaN();
    r.axialForce.assign(2, nan);
    r.strain.assign(2, nan);
    r.stress.assign(2, nan);
    r.beams.resize(2);
    r.planes.clear();
    r.planeGroup = {0, 0};
    r.planeState = state;
    const std::array<double, 2> sxx = {1.0, 3.0};
    for (std::size_t e = 0; e < 2; ++e) {
        const std::uint32_t first = r.planes.appendElement(4);
        for (std::size_t k = 0; k < 4; ++k) {
            r.planes.stress[first + k] = {.xx = sxx.at(e), .yy = 0.0, .xy = 0.0, .zz = 0.0};
            r.planes.strain[first + k] = {.xx = 1e-3 * sxx.at(e), .yy = 0.0, .xy = 0.0, .zz = 0.0};
        }
        r.planes.centroidStress.back() = r.planes.stress[first];
    }
    r.springForces.assign(nodes, Eigen::Vector3d::Zero());
    r.springForces[2] = Eigen::Vector3d(5.0, 0.0, 0.0);
    r.springMoments.assign(nodes, Eigen::Vector3d::Zero());
    return r;
}

s::AnalysisResult analysisOf(c::StaticResult r, s::ItemId item = {})
{
    s::AnalysisResult out;
    out.item = item;
    out.settings.type = s::AnalysisType::Linear;
    out.mesh = r.mesh;
    out.data = std::move(r);
    return out;
}

const c::StaticResult& staticOfResult(const s::AnalysisResult& result)
{
    const c::StaticResult* solved = fem::setup::staticOf(result);
    if (solved == nullptr) {
        throw std::logic_error("no static result");
    }
    return *solved;
}

bool isPlane(ResultQuantity q)
{
    return c::isPlaneQuantity(q);
}

struct Sink : fem::app::ResultSink
{
    int planeScenes = 0;
    int planeValueSets = 0;
    std::shared_ptr<const fem::render::PlaneScene> planeScene;
    std::shared_ptr<const std::vector<float>> planeValues;
    fem::render::ResultAnnotations annotations;
    std::optional<fem::render::ResultDisplay> display;

    void setResultScene(std::shared_ptr<const fem::render::ResultScene> /*scene*/,
                        std::shared_ptr<const std::vector<float>> /*values*/) override
    {}
    void setResultValues(std::shared_ptr<const std::vector<float>> /*values*/) override {}
    void setResultDisplay(const fem::render::ResultDisplay& d) override { display = d; }
    void setResultAnnotations(fem::render::ResultAnnotations a) override
    {
        annotations = std::move(a);
    }
    void setResultsShown(bool /*shown*/) override {}
    void setDiagramScene(std::shared_ptr<const fem::render::DiagramScene> /*scene*/) override {}
    void setDiagramDisplay(const fem::render::DiagramDisplay& /*display*/) override {}
    void setSectionScene(std::shared_ptr<const fem::render::SectionScene> /*scene*/,
                         std::shared_ptr<const std::vector<float>> /*values*/) override
    {}
    void setSectionValues(std::shared_ptr<const std::vector<float>> /*values*/) override {}
    void setPlaneScene(std::shared_ptr<const fem::render::PlaneScene> scene,
                       std::shared_ptr<const std::vector<float>> values) override
    {
        ++planeScenes;
        planeScene = std::move(scene);
        planeValues = std::move(values);
    }
    void setPlaneValues(std::shared_ptr<const std::vector<float>> values) override
    {
        ++planeValueSets;
        planeValues = std::move(values);
    }
};

void waitReady(fem::app::ResultView& view)
{
    QEventLoop loop;
    bool done = false;
    QObject::connect(&view, &fem::app::ResultView::ready, &loop, [&] {
        done = true;
        loop.quit();
    });
    QTimer::singleShot(60000, &loop, &QEventLoop::quit);
    loop.exec();
    REQUIRE(done);
}

// The labels of one kind.
std::vector<QString> labelsOf(const fem::render::ResultAnnotations& annotations,
                              fem::render::ResultLabel::Kind kind)
{
    std::vector<QString> out;
    for (const fem::render::ResultLabel& label : annotations.labels) {
        if (label.kind == kind) {
            out.push_back(label.text);
        }
    }
    return out;
}

} // namespace

// REQ-024-17, 23: the 2D quantities only with 2D elements, named by state.
TEST_CASE("the 2D quantities of a result", "[plane][plane_results]")
{
    fem::app::test::application();
    const s::AnalysisResult plane = analysisOf(planeResult());
    c::StaticResult bars = planeResult();
    bars.planes.clear();
    const s::AnalysisResult noPlanes = analysisOf(std::move(bars));

    const auto withPlanes = fem::app::quantitiesOf(plane);
    // REQ-025-21: all but Syz..Gzx, of 3D elements only, and (REQ-035-09)
    // Nxx..Vyz, of shells only.
    CHECK(withPlanes.size() == static_cast<std::size_t>(c::kResultQuantityCount) - 12);
    CHECK(std::ranges::count_if(withPlanes, isPlane) == 13);
    const auto without = fem::app::quantitiesOf(noPlanes);
    CHECK(std::ranges::none_of(without, isPlane));
    CHECK(fem::app::shownQuantity(noPlanes, ResultQuantity::VonMises) ==
          ResultQuantity::UMagnitude);
    CHECK(fem::app::shownQuantity(plane, ResultQuantity::VonMises) == ResultQuantity::VonMises);

    s::AnalysisResult buckling;
    buckling.settings.type = s::AnalysisType::Buckling;
    buckling.data = c::BucklingResult{};
    CHECK(std::ranges::none_of(fem::app::quantitiesOf(buckling), isPlane));

    CHECK_FALSE(fem::app::isAxisymmetric(plane));
    CHECK(fem::app::isAxisymmetric(analysisOf(planeResult(c::PlaneState::Axisymmetric))));
    CHECK(fem::app::quantityName(ResultQuantity::Sxx) == QStringLiteral("σx"));
    CHECK(fem::app::quantityName(ResultQuantity::Sxx, true) == QStringLiteral("σr"));
    CHECK(fem::app::quantityName(ResultQuantity::Syy, true) == QStringLiteral("σz"));
    CHECK(fem::app::quantityName(ResultQuantity::Sxy, true) == QStringLiteral("τrz"));
    CHECK(fem::app::quantityName(ResultQuantity::Szz, true) == QStringLiteral("σθ"));
    CHECK(fem::app::quantityName(ResultQuantity::Ezz, true) == QStringLiteral("εθ"));
    CHECK(fem::app::quantityName(ResultQuantity::VonMises, true) == QStringLiteral("von Mises"));
    // Stresses in force/length², strains without a unit.
    CHECK(fem::app::quantityUnit(ResultQuantity::VonMises) == s::quantity::kStress);
    const QString stress =
        fem::app::quantityTitle(ResultQuantity::Sxx, s::UnitSystem::NewtonMetre, false);
    CHECK(stress.startsWith(QStringLiteral("σx [")));
    CHECK(fem::app::quantityTitle(ResultQuantity::Exx, s::UnitSystem::NewtonMetre, false) ==
          QStringLiteral("εx"));
}

// REQ-024-17, 18: the scene and the values; another averaging: the values
// only.
TEST_CASE("the 2D elements of a prepared result", "[plane][plane_results]")
{
    auto result = std::make_shared<const s::AnalysisResult>(analysisOf(planeResult()));
    const auto prepared = fem::app::prepareResult(result, 0, ResultQuantity::Sxx);
    REQUIRE(prepared->planeScene);
    CHECK(prepared->planeScene->corners().count() == 8);
    REQUIRE(prepared->planeValues);
    CHECK(prepared->planeValues->size() == 8);
    CHECK(prepared->planeField.quantity == ResultQuantity::Sxx);
    CHECK(prepared->planeField.averaging == c::Averaging::Nodal);
    // The shared nodes average 1 and 3.
    CHECK(prepared->planeField.max.value == 3.0);
    CHECK(prepared->planeField.min.value == 1.0);
    CHECK(std::ranges::count(*prepared->planeValues, 2.0F) == 4);
    CHECK(prepared->autoScale > 1.0); // from the corners, not 1

    const auto element =
        fem::app::revalueResult(*prepared, ResultQuantity::Sxx, c::Averaging::Element);
    CHECK(element->planeScene == prepared->planeScene);
    CHECK(element->planeValues != prepared->planeValues);
    CHECK(element->planeField.averaging == c::Averaging::Element);
    CHECK(std::ranges::count(*element->planeValues, 2.0F) == 0);

    // REQ-024-17: the legend spans the 2D values (no bar has one).
    fem::app::ResultDisplaySettings settings;
    settings.quantity = ResultQuantity::Sxx;
    const fem::render::ResultDisplay display = fem::app::displayFor(
        settings, element->field, element->autoScale, false, &element->planeField);
    CHECK(display.min == 1.0);
    CHECK(display.max == 3.0);

    // No 2D elements: no scene.
    c::StaticResult bars = planeResult();
    bars.planes.clear();
    const auto none = fem::app::prepareResult(
        std::make_shared<const s::AnalysisResult>(analysisOf(std::move(bars))), 0,
        ResultQuantity::UMagnitude);
    CHECK_FALSE(none->planeScene);
    CHECK_FALSE(none->planeValues);
}

// REQ-024-19, 20: the query, the extremes and the spring forces.
TEST_CASE("the labels of the 2D elements", "[plane][plane_results]")
{
    fem::app::test::application();
    auto result = std::make_shared<const s::AnalysisResult>(analysisOf(planeResult()));
    const auto prepared = fem::app::prepareResult(result, 0, ResultQuantity::Sxx);
    REQUIRE(prepared->planeScene);
    fem::app::AnnotationInput in;
    in.result = result.get();
    in.fields = &prepared->fields;
    in.shape = prepared->shape.get();
    in.field = &prepared->field;
    in.settings.quantity = ResultQuantity::Sxx;
    in.display = fem::app::displayFor(in.settings, prepared->field, prepared->autoScale, false,
                                      &prepared->planeField);
    in.planeCorners = &prepared->planeScene->corners();
    in.planeField = &prepared->planeField;
    // Element 1 at its corner 1 (node 2, shared): average 2, its own 1.
    in.planeQuery = fem::render::PlanePick{
        .element = 0, .xi = Eigen::Vector2d(1.0, -1.0), .corner = 1, .node = 1};

    const fem::render::ResultAnnotations out = fem::app::annotationsFor(in);
    const auto query = labelsOf(out, fem::render::ResultLabel::Kind::Query);
    REQUIRE(query.size() == 1);
    CHECK(query[0].startsWith(QStringLiteral("element 1, node 2")));
    CHECK(query[0].contains(QStringLiteral("σx = 2")));
    CHECK(query[0].contains(QStringLiteral("(nodal average)")));
    CHECK(query[0].contains(QStringLiteral("σx = 1")));
    CHECK(query[0].contains(QStringLiteral("(element)")));
    CHECK(query[0].contains(
        QStringLiteral("u = (%1, 0, 0)").arg(fem::app::formatResult(0.01)))); // the locale's

    const auto extremes = labelsOf(out, fem::render::ResultLabel::Kind::Extreme);
    REQUIRE(extremes.size() == 2);
    CHECK(extremes[0].startsWith(QStringLiteral("max σx = 3")));
    CHECK(extremes[0].contains(QStringLiteral("element 2, node 3")));
    CHECK(extremes[1].startsWith(QStringLiteral("min σx = 1")));
    CHECK(extremes[1].contains(QStringLiteral("element 1, node 1")));

    const auto springs = labelsOf(out, fem::render::ResultLabel::Kind::Reaction);
    REQUIRE(springs.size() == 1);
    CHECK(springs[0].startsWith(QStringLiteral("Spring: Fx = 5")));

    // Without the reactions, no springs.
    in.settings.reactions = false;
    CHECK(labelsOf(fem::app::annotationsFor(in), fem::render::ResultLabel::Kind::Reaction).empty());
}

// REQ-024-17, 18, 19: the view sends the scene once and the values of
// another averaging.
TEST_CASE("the view of a result with 2D elements", "[plane][plane_results]")
{
    fem::app::test::application();
    fem::geom::Drawing const drawing;
    QUndoStack undo;
    fem::app::ModelController controller(&undo, drawing);
    s::Document d = controller.document();
    s::EditResult edit =
        s::addItem(d, s::LoadCase{.id = {}, .name = "case", .standard = {}, .category = {}});
    REQUIRE(edit.has_value());
    const s::ItemId item = s::idOf(edit->added.back());
    controller.push(std::move(edit).value(), QStringLiteral("case"));
    s::CaseOutcome outcome;
    outcome.result = analysisOf(planeResult(), item);
    controller.caseFinished(outcome);
    REQUIRE(controller.results().find(item) != nullptr);

    Sink sink;
    fem::app::ResultView view(&controller, &sink);
    fem::app::ResultDisplaySettings settings = view.settings();
    settings.quantity = ResultQuantity::Sxx;
    view.setSettings(settings);
    view.showResult(item, 0);
    view.setShown(true);
    waitReady(view);
    CHECK(sink.planeScenes == 1);
    REQUIRE(sink.planeScene);
    REQUIRE(sink.planeValues);
    const auto scene = sink.planeScene;
    const auto nodal = sink.planeValues;
    REQUIRE(sink.display.has_value());
    // NOLINTNEXTLINE(bugprone-unchecked-optional-access): required just above.
    CHECK(sink.display->max == 3.0);
    // The spring forces drawn with the reactions.
    CHECK(controller.symbolOptions().reactionForces.size() == 1);

    settings.averaging = c::Averaging::Element;
    view.setSettings(settings);
    waitReady(view);
    CHECK(view.sceneBuilds() == 1);
    CHECK(view.valueBuilds() == 1);
    CHECK(sink.planeScenes == 1);
    CHECK(sink.planeValueSets == 1);
    CHECK(sink.planeScene == scene);
    CHECK(sink.planeValues != nodal);
    REQUIRE(view.prepared());
    CHECK(view.prepared()->planeScene == scene);

    view.setPlaneQuery(fem::render::PlanePick{
        .element = 1, .xi = Eigen::Vector2d(0.0, 0.0), .corner = 0, .node = 1});
    const auto query = labelsOf(sink.annotations, fem::render::ResultLabel::Kind::Query);
    REQUIRE(query.size() == 1);
    CHECK(query[0].startsWith(QStringLiteral("element 2, node 2")));
    CHECK(query[0].contains(QStringLiteral("σx = 3")));
    CHECK_FALSE(query[0].contains(QStringLiteral("(nodal average)")));
    view.setQuery(std::nullopt);
    CHECK(labelsOf(sink.annotations, fem::render::ResultLabel::Kind::Query).empty());
}

// REQ-024-17, 20: the tables "Plane stresses" and "Spring forces".
TEST_CASE("the tables of the 2D elements and the springs", "[plane][plane_results]")
{
    fem::app::test::application();
    const s::AnalysisResult result = analysisOf(planeResult());
    fem::app::ResultsModel model;
    model.setResult(&result, s::UnitSystem::NewtonMetre);
    using Table = fem::app::ResultsModel::Table;
    const std::vector<Table> tables = model.tables();
    CHECK(std::ranges::find(tables, Table::PlaneStresses) != tables.end());
    CHECK(std::ranges::find(tables, Table::SpringForces) != tables.end());

    model.setTable(Table::PlaneStresses);
    // REQ-028-21: per element, the centroid and its four nodes.
    CHECK(model.rowCount() == 10);
    CHECK(model.columnCount() == 7);
    CHECK(model.headerData(1, Qt::Horizontal, Qt::DisplayRole).toString() ==
          QStringLiteral("Point"));
    CHECK(model.headerData(2, Qt::Horizontal, Qt::DisplayRole)
              .toString()
              .startsWith(QStringLiteral("σx [")));
    CHECK(model.headerData(6, Qt::Horizontal, Qt::DisplayRole)
              .toString()
              .startsWith(QStringLiteral("von Mises [")));
    CHECK(model.data(model.index(0, 0), Qt::DisplayRole).toLongLong() == 1);
    CHECK(model.data(model.index(0, 1), Qt::DisplayRole).toString() == QStringLiteral("centroid"));
    CHECK(model.data(model.index(1, 1), Qt::DisplayRole)
              .toString()
              .startsWith(QStringLiteral("node ")));
    CHECK(model.data(model.index(5, 0), Qt::DisplayRole).toLongLong() == 2);
    CHECK(model.data(model.index(5, 2), Qt::DisplayRole).toDouble() == 3.0);
    CHECK(model.data(model.index(5, 6), Qt::DisplayRole).toDouble() == 3.0);
    CHECK(model.data(model.index(9, 2), Qt::DisplayRole).toDouble() == 3.0);
    const fem::app::NamedIds ids = model.idsOf({model.index(5, 0), model.index(7, 3)});
    CHECK(ids.elements == std::vector<c::ExternalId>{2});

    model.setTable(Table::SpringForces);
    CHECK(model.rowCount() == 1);
    CHECK(model.data(model.index(0, 0), Qt::DisplayRole).toLongLong() == 3);
    CHECK(model.data(model.index(0, 1), Qt::DisplayRole).toDouble() == 5.0);

    const s::AnalysisResult axisymmetric = analysisOf(planeResult(c::PlaneState::Axisymmetric));
    model.setResult(&axisymmetric, s::UnitSystem::NewtonMetre);
    model.setTable(Table::PlaneStresses);
    CHECK(model.headerData(5, Qt::Horizontal, Qt::DisplayRole)
              .toString()
              .startsWith(QStringLiteral("σθ [")));

    // Without 2D elements or springs: the tables of 011.
    c::StaticResult bare = planeResult();
    bare.planes.clear();
    bare.springForces.clear();
    bare.springMoments.clear();
    const s::AnalysisResult bars = analysisOf(std::move(bare));
    model.setResult(&bars, s::UnitSystem::NewtonMetre);
    CHECK(model.tables() ==
          std::vector<Table>{Table::Displacements, Table::Reactions, Table::BarForces});
}
