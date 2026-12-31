// Feature 025 (design §5.4; REQ-025-21 to 24): the results of the 3D
// elements in the app: the quantities offered, the faces and their values,
// the averaging, the cut plane, the query and the tables.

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

// Two Hex8 side by side along x, 1 x 1 x 1 each (nodes 1 to 12, elements 1
// and 2), in one assignment: a constant stress xx = 1 in the first and 3 in
// the second.
std::shared_ptr<const c::Mesh> twoHexes()
{
    c::MeshBuilder builder;
    for (int k = 0; k < 2; ++k) {
        for (int j = 0; j < 2; ++j) {
            for (int i = 0; i < 3; ++i) {
                (void)checked(builder.addNode(c::ExternalId{1} + i + c::ExternalId{3} * j +
                                                  c::ExternalId{6} * k,
                                              Eigen::Vector3d(i, j, k)));
            }
        }
    }
    const auto id = [](int i, int j, int k) {
        return c::ExternalId{1} + i + c::ExternalId{3} * j + c::ExternalId{6} * k;
    };
    std::vector<c::ElementHandle> hexes;
    for (int e = 0; e < 2; ++e) {
        const std::array<c::ExternalId, 8> nodes = {
            id(e, 0, 0), id(e + 1, 0, 0), id(e + 1, 1, 0), id(e, 1, 0),
            id(e, 0, 1), id(e + 1, 0, 1), id(e + 1, 1, 1), id(e, 1, 1)};
        hexes.push_back(
            checked(builder.addElement(c::ElementType::Hex8, c::ExternalId{e} + 1, nodes)));
    }
    if (!builder.addGroup("block", 3, hexes)) {
        throw std::runtime_error("group");
    }
    return std::make_shared<const c::Mesh>(checked(builder.build()));
}

c::StaticResult solidResult()
{
    c::StaticResult r;
    r.mesh = twoHexes();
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
    r.solids.clear();
    r.solidGroup = {0, 0};
    const std::array<double, 2> sxx = {1.0, 3.0};
    for (std::size_t e = 0; e < 2; ++e) {
        const std::uint32_t first = r.solids.appendElement(8);
        for (std::size_t k = 0; k < 8; ++k) {
            r.solids.stress[first + k] = {.xx = sxx.at(e)};
            r.solids.strain[first + k] = {.xx = 1e-3 * sxx.at(e)};
        }
        r.solids.centroidStress.back() = r.solids.stress[first];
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

struct Sink : fem::app::ResultSink
{
    int solidScenes = 0;
    int solidValueSets = 0;
    int cutScenes = 0;
    int cutValueSets = 0;
    std::shared_ptr<const fem::render::SolidScene> solidScene;
    std::shared_ptr<const std::vector<float>> solidValues;
    std::shared_ptr<const fem::render::CutScene> cutScene;
    std::shared_ptr<const std::vector<float>> cutValues;
    std::optional<fem::render::CutPlane> clip;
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
    void setPlaneScene(std::shared_ptr<const fem::render::PlaneScene> /*scene*/,
                       std::shared_ptr<const std::vector<float>> /*values*/) override
    {}
    void setPlaneValues(std::shared_ptr<const std::vector<float>> /*values*/) override {}
    void setSolidScene(std::shared_ptr<const fem::render::SolidScene> scene,
                       std::shared_ptr<const std::vector<float>> values) override
    {
        ++solidScenes;
        solidScene = std::move(scene);
        solidValues = std::move(values);
    }
    void setSolidValues(std::shared_ptr<const std::vector<float>> values) override
    {
        ++solidValueSets;
        solidValues = std::move(values);
    }
    void setCutScene(std::shared_ptr<const fem::render::CutScene> scene,
                     std::shared_ptr<const std::vector<float>> values) override
    {
        ++cutScenes;
        cutScene = std::move(scene);
        cutValues = std::move(values);
    }
    void setCutValues(std::shared_ptr<const std::vector<float>> values) override
    {
        ++cutValueSets;
        cutValues = std::move(values);
    }
    void setClipPlane(std::optional<fem::render::CutPlane> plane) override { clip = plane; }
};

template <typename Signal>
void waitFor(fem::app::ResultView& view, Signal signal)
{
    QEventLoop loop;
    bool done = false;
    QObject::connect(&view, signal, &loop, [&] {
        done = true;
        loop.quit();
    });
    QTimer::singleShot(60000, &loop, &QEventLoop::quit);
    loop.exec();
    REQUIRE(done);
}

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

// REQ-025-21: the continuum quantities with 3D elements, Syz..Gzx only with
// them.
TEST_CASE("the 3D quantities of a result", "[solid][solid_results]")
{
    fem::app::test::application();
    const s::AnalysisResult solid = analysisOf(solidResult());
    CHECK(fem::app::hasSolids(solid));
    const auto quantities = fem::app::quantitiesOf(solid);
    CHECK(quantities.size() == static_cast<std::size_t>(c::kResultQuantityCount) - 8);
    CHECK(std::ranges::count_if(quantities,
                                [](ResultQuantity q) { return c::isSolidQuantity(q); }) == 4);
    CHECK(fem::app::shownQuantity(solid, ResultQuantity::Syz) == ResultQuantity::Syz);
    CHECK(fem::app::shownQuantity(solid, ResultQuantity::VonMises) == ResultQuantity::VonMises);

    c::StaticResult bare = solidResult();
    bare.solids.clear();
    const s::AnalysisResult bars = analysisOf(std::move(bare));
    CHECK_FALSE(fem::app::hasSolids(bars));
    CHECK(fem::app::quantitiesOf(bars).size() == 13);
    CHECK(fem::app::shownQuantity(bars, ResultQuantity::Syz) == ResultQuantity::UMagnitude);

    s::AnalysisResult buckling;
    buckling.settings.type = s::AnalysisType::Buckling;
    buckling.data = c::BucklingResult{};
    CHECK(fem::app::quantitiesOf(buckling).size() == 7);

    CHECK(fem::app::quantityName(ResultQuantity::Syz) == QStringLiteral("τyz"));
    CHECK(fem::app::quantityName(ResultQuantity::Gzx) == QStringLiteral("γzx"));
    CHECK(fem::app::quantityUnit(ResultQuantity::Szx) == s::quantity::kStress);
    CHECK(fem::app::quantityTitle(ResultQuantity::Gyz, s::UnitSystem::NewtonMetre, false) ==
          QStringLiteral("γyz"));
}

// REQ-025-21, 22: the faces and their values; another averaging: the values
// only; the legend spans the 3D values.
TEST_CASE("the 3D elements of a prepared result", "[solid][solid_results]")
{
    auto result = std::make_shared<const s::AnalysisResult>(analysisOf(solidResult()));
    const auto prepared = fem::app::prepareResult(result, 0, ResultQuantity::Sxx);
    REQUIRE(prepared->solidScene);
    CHECK(prepared->solidScene->corners().count() == 16);
    REQUIRE(prepared->solidValues);
    CHECK(prepared->solidValues->size() == prepared->solidScene->vertexCorners().size());
    CHECK(prepared->solidField.quantity == ResultQuantity::Sxx);
    CHECK(prepared->solidField.max.value == 3.0);
    CHECK(prepared->solidField.min.value == 1.0);
    // The shared nodes average 1 and 3.
    CHECK(std::ranges::count(prepared->solidField.values, 2.0F) == 8);
    CHECK(prepared->autoScale > 1.0);
    CHECK((prepared->solidMin - Eigen::Vector3d(0, 0, 0)).norm() < 1e-12);
    CHECK((prepared->solidMax - Eigen::Vector3d(2, 1, 1)).norm() < 1e-12);

    const auto element =
        fem::app::revalueResult(*prepared, ResultQuantity::Sxx, c::Averaging::Element);
    CHECK(element->solidScene == prepared->solidScene);
    CHECK(element->solidValues != prepared->solidValues);
    CHECK(std::ranges::count(element->solidField.values, 2.0F) == 0);

    fem::app::ResultDisplaySettings settings;
    settings.quantity = ResultQuantity::Sxx;
    const fem::render::ResultDisplay display = fem::app::displayFor(
        settings, element->field, element->autoScale, false, nullptr, &element->solidField);
    CHECK(display.min == 1.0);
    CHECK(display.max == 3.0);
}

// REQ-025-22, 23, 24: the view sends the faces once, the values of another
// averaging or quantity, the section of the cut plane and the query.
TEST_CASE("the view of a result with 3D elements", "[solid][solid_results]")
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
    outcome.result = analysisOf(solidResult(), item);
    controller.caseFinished(outcome);
    REQUIRE(controller.results().find(item) != nullptr);

    Sink sink;
    fem::app::ResultView view(&controller, &sink);
    std::optional<std::array<double, 2>> range;
    bool available = false;
    QObject::connect(&view, &fem::app::ResultView::cutRangeChanged,
                     [&](bool on, double min, double max) {
                         available = on;
                         range = std::array{min, max};
                     });
    fem::app::ResultDisplaySettings settings = view.settings();
    settings.quantity = ResultQuantity::Sxx;
    view.setSettings(settings);
    view.showResult(item, 0);
    view.setShown(true);
    waitFor(view, &fem::app::ResultView::ready);
    CHECK(sink.solidScenes == 1);
    REQUIRE(sink.solidScene);
    REQUIRE(sink.solidValues);
    const auto scene = sink.solidScene;
    const auto nodal = sink.solidValues;
    REQUIRE(sink.display.has_value());
    // NOLINTNEXTLINE(bugprone-unchecked-optional-access): required just above.
    CHECK(sink.display->max == 3.0);
    CHECK(available);
    CHECK(range == std::optional(std::array{0.0, 2.0}));
    CHECK(sink.cutScenes == 0);
    CHECK_FALSE(sink.clip.has_value());

    // REQ-025-21: another averaging: the values only.
    settings.averaging = c::Averaging::Element;
    view.setSettings(settings);
    waitFor(view, &fem::app::ResultView::ready);
    CHECK(view.sceneBuilds() == 1);
    CHECK(sink.solidScenes == 1);
    CHECK(sink.solidValueSets == 1);
    CHECK(sink.solidScene == scene);
    CHECK(sink.solidValues != nodal);

    // REQ-025-23: a cut normal to X, inside the second element.
    settings.cutAxis = fem::app::CutAxis::X;
    settings.cutPosition = 0.6;
    view.setSettings(settings);
    waitFor(view, &fem::app::ResultView::cutReady);
    CHECK(view.cutBuilds() == 1);
    REQUIRE(sink.cutScene);
    CHECK_FALSE(sink.cutScene->empty());
    REQUIRE(sink.cutValues);
    CHECK(sink.cutValues->size() == sink.cutScene->corners().size());
    REQUIRE(sink.clip.has_value());
    // NOLINTBEGIN(bugprone-unchecked-optional-access): required just above.
    CHECK(std::abs(sink.clip->point.x() - 1.2) < 1e-12);
    CHECK(sink.clip->normal == Eigen::Vector3d::UnitX());
    // NOLINTEND(bugprone-unchecked-optional-access)
    CHECK(range == std::optional(std::array{0.0, 2.0}));

    // Moved: another section; flipped: the normal reversed.
    settings.cutPosition = 0.25;
    settings.cutFlipped = true;
    view.setSettings(settings);
    waitFor(view, &fem::app::ResultView::cutReady);
    CHECK(view.cutBuilds() == 2);
    REQUIRE(sink.clip.has_value());
    // NOLINTBEGIN(bugprone-unchecked-optional-access): required just above.
    CHECK(sink.clip->point.x() == 0.5);
    CHECK(sink.clip->normal == -Eigen::Vector3d::UnitX());
    // NOLINTEND(bugprone-unchecked-optional-access)
    // Inside the first element only: its value, 1.
    REQUIRE(sink.cutValues);
    CHECK(std::ranges::all_of(*sink.cutValues, [](float v) { return std::abs(v - 1.0F) < 1e-6F; }));

    // Another quantity: the values of the section, not the section again.
    const int cutScenes = sink.cutScenes;
    settings.quantity = ResultQuantity::Exx;
    view.setSettings(settings);
    waitFor(view, &fem::app::ResultView::ready);
    CHECK(sink.cutScenes == cutScenes);
    CHECK(sink.cutValueSets == 1);
    CHECK(view.cutBuilds() == 2);
    REQUIRE(sink.cutValues);
    CHECK(std::ranges::all_of(*sink.cutValues,
                              [](float v) { return std::abs(v - 1e-3F) < 1e-9F + 1e-6F * 1e-3F; }));

    // REQ-025-24: the query of element 2.
    settings.quantity = ResultQuantity::Sxx;
    view.setSettings(settings);
    waitFor(view, &fem::app::ResultView::ready);
    view.setSolidQuery(fem::render::SolidPick{
        .element = 1, .corner = 1, .node = 2, .point = Eigen::Vector3d(2.0, 0.0, 0.0)});
    const auto query = labelsOf(sink.annotations, fem::render::ResultLabel::Kind::Query);
    REQUIRE(query.size() == 1);
    CHECK(query[0].startsWith(QStringLiteral("element 2, node 3")));
    CHECK(query[0].contains(QStringLiteral("σx at the corners: 3; 3; 3; 3; 3; 3; 3; 3")));
    CHECK(query[0].contains(QStringLiteral("Centroid: σx = 3, σy = 0, σz = 0")));
    CHECK(query[0].contains(QStringLiteral("τxy = 0, τyz = 0, τzx = 0")));
    CHECK(query[0].contains(QStringLiteral("von Mises = 3")));
    CHECK_FALSE(query[0].contains(QStringLiteral("(nodal average)"))); // per element
    view.setQuery(std::nullopt);
    CHECK(labelsOf(sink.annotations, fem::render::ResultLabel::Kind::Query).empty());

    // The extremes among the corners of the 3D elements.
    const auto extremes = labelsOf(sink.annotations, fem::render::ResultLabel::Kind::Extreme);
    REQUIRE(extremes.size() == 2);
    CHECK(extremes[0].startsWith(QStringLiteral("max σx = 3")));
    CHECK(extremes[1].startsWith(QStringLiteral("min σx = 1")));

    // Off: no section, no clip.
    settings.cutAxis = fem::app::CutAxis::Off;
    view.setSettings(settings);
    CHECK_FALSE(sink.cutScene);
    CHECK_FALSE(sink.clip.has_value());

    // A position dragged quickly: the latest wins.
    settings.cutAxis = fem::app::CutAxis::Z;
    for (const double at : {0.1, 0.2, 0.3, 0.75}) {
        settings.cutPosition = at;
        view.setSettings(settings);
    }
    waitFor(view, &fem::app::ResultView::cutReady);
    REQUIRE(sink.clip.has_value());
    // NOLINTNEXTLINE(bugprone-unchecked-optional-access): required just above.
    CHECK(sink.clip->point.z() == 0.75);
    REQUIRE(view.cutScene());
    // NOLINTNEXTLINE(bugprone-unchecked-optional-access): checked by a REQUIRE.
    CHECK(view.cutScene()->plane() == *sink.clip);

    // Hidden: the cut goes.
    view.setShown(false);
    CHECK_FALSE(sink.cutScene);
    CHECK_FALSE(sink.clip.has_value());
}

// REQ-025-24: the table "Solid stresses", with the spring forces.
TEST_CASE("the table of the 3D elements", "[solid][solid_results]")
{
    fem::app::test::application();
    const s::AnalysisResult result = analysisOf(solidResult());
    fem::app::ResultsModel model;
    model.setResult(&result, s::UnitSystem::NewtonMetre);
    using Table = fem::app::ResultsModel::Table;
    CHECK(model.tables() == std::vector<Table>{Table::Displacements, Table::Reactions,
                                               Table::BarForces, Table::SolidStresses,
                                               Table::SpringForces});

    model.setTable(Table::SolidStresses);
    // REQ-028-21: per element, the centroid and its eight nodes.
    CHECK(model.rowCount() == 18);
    CHECK(model.columnCount() == 9);
    CHECK(model.headerData(0, Qt::Horizontal, Qt::DisplayRole).toString() ==
          QStringLiteral("Element"));
    CHECK(model.headerData(1, Qt::Horizontal, Qt::DisplayRole).toString() ==
          QStringLiteral("Point"));
    CHECK(model.headerData(4, Qt::Horizontal, Qt::DisplayRole)
              .toString()
              .startsWith(QStringLiteral("σz [")));
    CHECK(model.headerData(7, Qt::Horizontal, Qt::DisplayRole)
              .toString()
              .startsWith(QStringLiteral("τzx [")));
    CHECK(model.headerData(8, Qt::Horizontal, Qt::DisplayRole)
              .toString()
              .startsWith(QStringLiteral("von Mises [")));
    CHECK(model.data(model.index(9, 0), Qt::DisplayRole).toLongLong() == 2);
    CHECK(model.data(model.index(9, 1), Qt::DisplayRole).toString() == QStringLiteral("centroid"));
    CHECK(model.data(model.index(9, 2), Qt::DisplayRole).toDouble() == 3.0);
    CHECK(model.data(model.index(17, 2), Qt::DisplayRole).toDouble() == 3.0);
    CHECK(model.data(model.index(0, 8), Qt::DisplayRole).toDouble() == 1.0);
    CHECK(model.idsOf({model.index(9, 0)}).elements == std::vector<c::ExternalId>{2});
}

TEST_CASE("REQ-033-12: the 3D elements of a mode", "[solid][solid_results][modal]")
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

    const c::StaticResult solved = solidResult();
    c::ModalResult modal;
    modal.modes.resize(1);
    modal.modes[0].frequency = 7.5;
    modal.modes[0].displacements = solved.displacements;
    modal.modes[0].rotations = solved.rotations;
    modal.roles.assign(static_cast<std::size_t>(solved.mesh->elementCount()), c::ElementRole::None);
    for (std::size_t e = 0; e < modal.roles.size(); ++e) {
        if (solved.solidGroup[e] >= 0) {
            modal.roles[e] = c::ElementRole::Solid;
        }
    }
    s::AnalysisResult result;
    result.item = item;
    result.settings.type = s::AnalysisType::Modal;
    result.mesh = solved.mesh;
    result.data = std::move(modal);
    s::CaseOutcome outcome;
    outcome.result = std::move(result);
    controller.caseFinished(outcome);

    Sink sink;
    fem::app::ResultView view(&controller, &sink);
    fem::app::ResultDisplaySettings settings = view.settings();
    settings.quantity = ResultQuantity::VonMises; // not offered: |u|
    settings.cutAxis = fem::app::CutAxis::X;
    settings.cutPosition = 0.25;
    view.setSettings(settings);
    view.showResult(item, 0);
    view.setShown(true);
    waitFor(view, &fem::app::ResultView::cutReady);
    REQUIRE(sink.solidScene);
    REQUIRE(sink.solidValues);
    CHECK(sink.solidScene->corners().elements.size() == 2);
    CHECK(view.prepared()->solidField.quantity == ResultQuantity::UMagnitude);
    CHECK(std::abs(view.prepared()->solidField.max.value - 0.11) < 1e-12);
    // REQ-025-23: the cut plane too.
    REQUIRE(sink.cutScene);
    REQUIRE(sink.cutValues);
    CHECK_FALSE(sink.cutValues->empty());
    CHECK(sink.annotations.headline.contains(
        QStringLiteral("Mode 1: %1 Hz").arg(fem::app::formatResult(7.5))));

    fem::render::SolidPick pick;
    pick.element = 0;
    view.setSolidQuery(pick);
    const auto queries = labelsOf(sink.annotations, fem::render::ResultLabel::Kind::Query);
    REQUIRE(queries.size() == 1);
    CHECK_FALSE(queries[0].contains(QString::fromUtf8("σ")));
    CHECK(queries[0].endsWith(QLatin1Char(')')));
}

// REQ-034-15: another instant moves the same faces, and the section of the
// cut plane stays until the new one is made.
TEST_CASE("REQ-034-15: the 3D elements of the instants", "[solid][solid_results][transient]")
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

    const c::StaticResult solved = solidResult();
    c::TransientResult transient;
    for (const double factor : {0.0, 1.0, -2.0}) {
        c::TransientFrame frame;
        frame.time = 0.1 * static_cast<double>(transient.frames.size());
        frame.state = solved;
        for (Eigen::Vector3d& u : frame.state.displacements) {
            u *= factor;
        }
        for (c::SolidTensor& stress : frame.state.solids.stress) {
            stress.xx *= factor;
        }
        transient.frames.push_back(std::move(frame));
    }
    s::AnalysisResult result;
    result.item = item;
    result.settings.type = s::AnalysisType::Transient;
    result.mesh = solved.mesh;
    result.data = std::move(transient);
    s::CaseOutcome outcome;
    outcome.result = std::move(result);
    controller.caseFinished(outcome);

    Sink sink;
    fem::app::ResultView view(&controller, &sink);
    fem::app::ResultDisplaySettings settings = view.settings();
    settings.quantity = ResultQuantity::Sxx;
    settings.cutAxis = fem::app::CutAxis::X;
    view.setSettings(settings);
    view.showResult(item, 1);
    view.setShown(true);
    waitFor(view, &fem::app::ResultView::cutReady);
    REQUIRE(view.isSettled());
    const auto first = sink.solidScene;
    const auto cut = sink.cutScene;
    REQUIRE(first);
    REQUIRE(cut);
    CHECK(view.prepared()->range == std::optional(std::pair{-6.0, 3.0}));

    view.showResult(item, 2);
    waitFor(view, &fem::app::ResultView::ready);
    CHECK_FALSE(view.isSettled()); // the section is being made
    CHECK(sink.cutScene == cut);
    waitFor(view, &fem::app::ResultView::cutReady);
    CHECK(view.isSettled());
    CHECK(sink.cutScene != cut);
    REQUIRE(sink.solidScene);
    CHECK(sink.solidScene != first);
    // The faces as if made again.
    const c::StaticResult* state = s::staticOf(*view.prepared()->result, 2);
    REQUIRE(state != nullptr);
    const auto made = fem::render::buildSolidScene(*state, c::solidCorners(*state));
    const auto moved = sink.solidScene->surface().vertices();
    REQUIRE(moved.size() == made->surface().vertices().size());
    for (std::size_t v = 0; v < moved.size(); ++v) {
        CHECK(moved[v].position == made->surface().vertices()[v].position);
        CHECK(moved[v].displacement == made->surface().vertices()[v].displacement);
    }
    CHECK(view.prepared()->solidField.min.value == -6.0);
    CHECK(view.prepared()->range == std::optional(std::pair{-6.0, 3.0}));
    // The scale of the largest instant: 2 x 0.11, on 2 m.
    CHECK(std::abs(view.prepared()->autoScale - 0.1 * 2.0 / 0.22) < 1e-9);
    CHECK(view.cutRange() == std::optional(std::pair{0.0, 2.0}));

    fem::app::ResultsModel model;
    model.setResult(view.prepared()->result.get(), s::UnitSystem::NewtonMetre);
    model.setTable(fem::app::ResultsModel::Table::SolidStresses);
    CHECK(model.rowCount() == 18);
    model.setMode(2);
    CHECK(model.data(model.index(17, 2), Qt::DisplayRole).toDouble() == -6.0);
}
