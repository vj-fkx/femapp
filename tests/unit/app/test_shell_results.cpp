// Feature 035 (design 035 §4.7; REQ-035-09, 10, 12): the results of the shells
// in the app: the quantities offered, their names and units, the scene in
// space and the values at the side chosen, the ranges over the instants, the
// query, the extremes, the tables, and a mode of vibration of shells.

#include "result_display_settings.hpp"
#include "result_view.hpp"
#include "results_model.hpp"
#include "shell_text.hpp"
#include "test_application.hpp"
#include "transient_ranges.hpp"

#include <fem/core/mesh_builder.hpp>
#include <fem/core/shell.hpp>
#include <fem/core/static_analysis.hpp>

#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace {

namespace s = fem::setup;
namespace c = fem::core;
using fem::app::ResultsModel;
using fem::core::ResultQuantity;
using fem::core::ShellSide;
using Vec = Eigen::Vector3d;

constexpr double kThickness = 0.5;
constexpr double kMx = 2.0;       // of the first shell
constexpr double kSurface = 48.0; // 6 M / t^2, at the top

template <typename T>
T checked(c::Expected<T> value)
{
    if (!value) {
        throw std::runtime_error(value.error().message);
    }
    return std::move(*value);
}

// A Quad4 in the plane z = 0 (element 1), another standing on its side x = 1
// (element 2), and a bar on that side (element 3); nodes 1 to 6.
std::shared_ptr<const c::Mesh> foldedMesh()
{
    c::MeshBuilder builder;
    const std::array<Vec, 6> nodes = {Vec(0, 0, 0), Vec(1, 0, 0), Vec(1, 1, 0),
                                      Vec(0, 1, 0), Vec(1, 0, 1), Vec(1, 1, 1)};
    for (std::size_t i = 0; i < nodes.size(); ++i) {
        (void)checked(builder.addNode(static_cast<c::ExternalId>(i + 1), nodes.at(i)));
    }
    const std::array<c::ExternalId, 4> flat = {1, 2, 3, 4};
    const std::array<c::ExternalId, 4> standing = {2, 3, 6, 5};
    const std::array<c::ExternalId, 2> bar = {2, 3};
    (void)checked(builder.addElement(c::ElementType::Quad4, 1, flat));
    (void)checked(builder.addElement(c::ElementType::Quad4, 2, standing));
    (void)checked(builder.addElement(c::ElementType::Line2, 3, bar));
    return std::make_shared<const c::Mesh>(checked(builder.build()));
}

c::ElementIndex indexOf(const c::Mesh& mesh, c::ExternalId id)
{
    const auto found = mesh.findElement(id);
    if (!found) {
        throw std::logic_error("no such element");
    }
    return *found;
}

// The shells: Mx = kMx in element 1 and -kMx in element 2, Vy = 7 in both.
c::StaticResult shellResult(double factor = 1.0)
{
    c::StaticResult r;
    r.mesh = foldedMesh();
    const c::ElementIndex first = indexOf(*r.mesh, 1);
    const c::ElementIndex bar = indexOf(*r.mesh, 3);
    const auto nodes = static_cast<std::size_t>(r.mesh->nodeCount());
    r.displacements.assign(nodes, Vec(0, 0, 0.01 * factor));
    r.rotations.assign(nodes, Vec::Zero());
    r.reactions.assign(nodes, Vec::Zero());
    r.reactionMoments.assign(nodes, Vec::Zero());
    r.reactionMoments[0] = Vec(3, 0, 0);
    const double nan = std::numeric_limits<double>::quiet_NaN();
    r.axialForce.assign(3, nan);
    r.axialForce[static_cast<std::size_t>(bar)] = 5.0 * factor;
    r.strain.assign(3, nan);
    r.stress.assign(3, nan);
    r.beams.resize(3);
    for (c::ElementIndex e = 0; e < 3; ++e) {
        const bool shell = e != bar;
        r.shellGroup.push_back(shell ? 0 : -1);
        r.shellThickness.push_back(shell ? kThickness : 0.0);
        r.shellFrames.push_back(e == first
                                    ? c::ShellFrame{}
                                    : c::ShellFrame{.x = Vec::UnitY(), .normal = Vec::UnitX()});
        const std::uint32_t count = shell ? 4U : 0U;
        const std::uint32_t at = r.shells.appendElement(count);
        for (std::uint32_t k = 0; k < count; ++k) {
            r.shells.stress[at + k].mxx = (e == first ? kMx : -kMx) * factor;
            r.shells.stress[at + k].vyz = 7.0;
        }
        if (shell) {
            r.shells.centroidStress.back() = r.shells.stress[at];
        }
    }
    return r;
}

s::AnalysisResult analysisOf(c::StaticResult r)
{
    s::AnalysisResult out;
    out.settings.type = s::AnalysisType::Linear;
    out.mesh = r.mesh;
    out.supported = {0};
    out.data = std::move(r);
    return out;
}

std::shared_ptr<const s::AnalysisResult> shared(s::AnalysisResult result)
{
    return std::make_shared<const s::AnalysisResult>(std::move(result));
}

std::string text(const QVariant& value)
{
    return value.toString().toStdString();
}

} // namespace

TEST_CASE("REQ-035-09, 12: the quantities of the shells beside those of the bars",
          "[app][shell][shell_results]")
{
    fem::app::test::application();
    const s::AnalysisResult result = analysisOf(shellResult());
    CHECK(fem::app::hasShells(result));
    const auto offered = fem::app::quantitiesOf(result);
    for (const ResultQuantity q : {ResultQuantity::My, ResultQuantity::Sxx, ResultQuantity::Exx,
                                   ResultQuantity::Nxx, ResultQuantity::Vyz}) {
        CHECK(std::ranges::find(offered, q) != offered.end());
    }
    // Neither those of 3D elements nor the strain across the thickness.
    CHECK(std::ranges::find(offered, ResultQuantity::Syz) == offered.end());
    CHECK(std::ranges::find(offered, ResultQuantity::Ezz) == offered.end());
    CHECK(fem::app::shownQuantity(result, ResultQuantity::Ezz) == ResultQuantity::UMagnitude);
    CHECK(fem::app::shownQuantity(result, ResultQuantity::Mxx) == ResultQuantity::Mxx);

    // The moment of a bar and that of a shell have different names.
    CHECK(fem::app::quantityName(ResultQuantity::My) == QStringLiteral("My"));
    CHECK(fem::app::quantityName(ResultQuantity::Myy) == QStringLiteral("My (shell)"));
    CHECK(fem::app::quantityName(ResultQuantity::Vyz) == QStringLiteral("Vy (shell)"));
    const auto title = [](ResultQuantity q, std::optional<ShellSide> side) {
        return fem::app::quantityTitle(q, s::UnitSystem::KilonewtonMetre, false, false, side);
    };
    CHECK(title(ResultQuantity::Myy, ShellSide::Top) == QStringLiteral("My (shell) [kN·m/m]"));
    CHECK(title(ResultQuantity::Nxx, ShellSide::Top) == QStringLiteral("Nx (shell) [kN/m]"));
    CHECK(title(ResultQuantity::Sxx, ShellSide::Bottom) == QStringLiteral("σx, bottom [kN/m²]"));
    CHECK(title(ResultQuantity::Sxx, std::nullopt) == QStringLiteral("σx [kN/m²]"));
    CHECK(title(ResultQuantity::Exx, ShellSide::Middle) == QStringLiteral("εx, middle"));
    CHECK(title(ResultQuantity::Ux, ShellSide::Top) == QStringLiteral("u [m]"));

    // REQ-035-10: only the stresses and strains depend on the side.
    CHECK(fem::app::dependsOnSide(ResultQuantity::VonMises));
    CHECK_FALSE(fem::app::dependsOnSide(ResultQuantity::Mxx));
    CHECK_FALSE(fem::app::dependsOnSide(ResultQuantity::UMagnitude));
}

TEST_CASE("REQ-035-10, 12: the shells of a prepared result, at each side",
          "[app][shell][shell_results]")
{
    const auto result = shared(analysisOf(shellResult()));
    const auto prepared = fem::app::prepareResult(result, 0, ResultQuantity::Sxx);
    REQUIRE(prepared->planeScene);
    CHECK(prepared->planeScene->corners().count() == 8);
    CHECK(prepared->side == ShellSide::Top);
    // The fold is not averaged (REQ-035-11): the top of one is in tension, of
    // the other in compression.
    CHECK(std::abs(prepared->planeField.max.value - kSurface) < 1e-9);
    CHECK(std::abs(prepared->planeField.min.value + kSurface) < 1e-9);
    // In space: the second stands up to z = 1.
    double height = 0.0;
    for (const auto& v : prepared->planeScene->vertices()) {
        height = std::max(height,
                          static_cast<double>(v.position[2]) + prepared->planeScene->origin().z());
    }
    CHECK(std::abs(height - 1.0) < 1e-6);

    const auto middle = fem::app::revalueResult(*prepared, ResultQuantity::Sxx, c::Averaging::Nodal,
                                                nullptr, ShellSide::Middle);
    CHECK(middle->planeScene == prepared->planeScene);
    CHECK(middle->side == ShellSide::Middle);
    CHECK(std::abs(middle->planeField.max.value) < 1e-12);
    const auto bottom = fem::app::revalueResult(*prepared, ResultQuantity::Sxx, c::Averaging::Nodal,
                                                nullptr, ShellSide::Bottom);
    REQUIRE(bottom->planeValues);
    REQUIRE(bottom->planeValues->size() == prepared->planeValues->size());
    for (std::size_t k = 0; k < bottom->planeValues->size(); ++k) {
        CHECK((*bottom->planeValues)[k] == -(*prepared->planeValues)[k]);
    }

    // A force of the shells has no values on the bar.
    const auto moment = fem::app::revalueResult(*prepared, ResultQuantity::Mxx);
    CHECK(moment->planeField.max.value == kMx);
    CHECK(std::ranges::none_of(moment->field.values, [](double v) { return std::isfinite(v); }));
}

TEST_CASE("REQ-035-12: the query, the extremes and the legend of the shells",
          "[app][shell][shell_results]")
{
    fem::app::test::application();
    const auto result = shared(analysisOf(shellResult()));
    const auto prepared = fem::app::prepareResult(result, 0, ResultQuantity::Sxx, {}, nullptr,
                                                  s::UnitSystem::KilonewtonMetre,
                                                  c::Averaging::Nodal, {}, ShellSide::Bottom);
    REQUIRE(prepared->planeScene);
    fem::app::AnnotationInput in;
    in.result = result.get();
    in.fields = &prepared->fields;
    in.shape = prepared->shape.get();
    in.field = &prepared->field;
    in.units = s::UnitSystem::KilonewtonMetre;
    in.settings.quantity = ResultQuantity::Sxx;
    in.settings.side = ShellSide::Bottom;
    in.display = fem::app::displayFor(in.settings, prepared->field, prepared->autoScale, false,
                                      &prepared->planeField);
    CHECK(std::abs(in.display.max - kSurface) < 1e-9);
    in.planeCorners = &prepared->planeScene->corners();
    in.planeField = &prepared->planeField;
    in.planeQuery = fem::render::PlanePick{.element = indexOf(*result->mesh, 1),
                                           .xi = Eigen::Vector2d::Zero(),
                                           .corner = 0,
                                           .node = 0};
    const fem::render::ResultAnnotations out = fem::app::annotationsFor(in);
    REQUIRE(out.legend.has_value());
    CHECK(out.legend.value_or(fem::render::ResultLegend{}).title ==
          QStringLiteral("σx, bottom [kN/m²]"));
    QString query;
    QString largest;
    QString reaction;
    for (const auto& label : out.labels) {
        using Kind = fem::render::ResultLabel::Kind;
        if (label.kind == Kind::Query) {
            query = label.text;
        } else if (label.kind == Kind::Extreme && largest.isEmpty()) {
            largest = label.text;
        } else if (label.kind == Kind::Reaction) {
            reaction = label.text;
        }
    }
    INFO(query.toStdString());
    CHECK(query.contains(QStringLiteral("σx, bottom = -48 kN/m² (element)")));
    CHECK(query.contains(QStringLiteral("Mx = 2, My = 0, Mxy = 0 kN·m/m")));
    CHECK(query.contains(QStringLiteral("Vx = 0, Vy = 7 kN/m")));
    CHECK(largest.startsWith(QStringLiteral("max σx, bottom = 48 kN/m²")));
    CHECK(largest.contains(QStringLiteral("element 2")));
    CHECK(reaction == QStringLiteral("Mx = 3 kN·m")); // of a node of the shells
}

TEST_CASE("REQ-035-09, 10, 12: the tables of the shells", "[app][shell][shell_results]")
{
    const s::AnalysisResult result = analysisOf(shellResult());
    ResultsModel model;
    model.setResult(&result, s::UnitSystem::KilonewtonMetre);
    const auto tables = model.tables();
    REQUIRE(std::ranges::find(tables, ResultsModel::Table::ShellForces) != tables.end());
    REQUIRE(std::ranges::find(tables, ResultsModel::Table::ShellStresses) != tables.end());

    model.setTable(ResultsModel::Table::ShellForces);
    REQUIRE(model.columnCount() == 10);
    REQUIRE(model.rowCount() == 10); // two shells: the centroid and four nodes each
    const auto header = [&](int column) {
        return text(model.headerData(column, Qt::Horizontal, Qt::DisplayRole));
    };
    const auto cell = [&](int row, int column) {
        return model.data(model.index(row, column), Qt::DisplayRole);
    };
    // The rows of element 1, wherever the mesh puts it.
    const int first = cell(0, 0).toLongLong() == 1 ? 0 : 5;
    const int second = 5 - first;
    CHECK(header(2) == "Nx [kN/m]");
    CHECK(header(5) == "Mx [kN·m/m]");
    CHECK(header(9) == "Vy [kN/m]");
    CHECK(text(cell(first, 1)) == "centroid");
    CHECK(text(cell(first + 1, 1)) == "node 1");
    CHECK(cell(first + 1, 5).toDouble() == kMx);
    CHECK(cell(second + 2, 5).toDouble() == -kMx);
    CHECK(cell(second + 2, 9).toDouble() == 7.0);
    CHECK(model.idsOf({model.index(second + 2, 0)}).elements == std::vector<c::ExternalId>{2});

    model.setTable(ResultsModel::Table::ShellStresses);
    REQUIRE(model.columnCount() == 9);
    CHECK(header(2) == "σx, top [kN/m²]");
    CHECK(std::abs(cell(first, 2).toDouble() - kSurface) < 1e-9);
    CHECK(std::abs(cell(first, 8).toDouble() - kSurface) < 1e-9); // von Mises
    model.setShellSide(ShellSide::Bottom);
    CHECK(header(2) == "σx, bottom [kN/m²]");
    CHECK(std::abs(cell(first, 2).toDouble() + kSurface) < 1e-9);
    CHECK(std::abs(cell(first, 7).toDouble() + kSurface) < 1e-9); // the least principal one

    // Without shells: neither table.
    c::StaticResult bare = shellResult();
    bare.shells.clear();
    const s::AnalysisResult bars = analysisOf(std::move(bare));
    model.setResult(&bars, s::UnitSystem::KilonewtonMetre);
    const auto without = model.tables();
    CHECK(std::ranges::find(without, ResultsModel::Table::ShellForces) == without.end());
}

TEST_CASE("REQ-035-10: the ranges over the instants are those of the side",
          "[app][shell][shell_results][transient]")
{
    c::TransientResult transient;
    for (const double factor : {0.5, 2.0, 1.0}) {
        c::TransientFrame frame;
        frame.time = factor;
        frame.state = shellResult(factor);
        // Only the first shell bends.
        for (c::ShellTensor& f : frame.state.shells.stress) {
            f.mxx = std::max(f.mxx, 0.0);
        }
        transient.frames.push_back(std::move(frame));
    }
    s::AnalysisResult result;
    result.settings.type = s::AnalysisType::Transient;
    result.mesh = transient.frames.front().state.mesh;
    result.data = std::move(transient);
    fem::app::TransientRanges ranges(shared(std::move(result)));
    using Key = fem::app::TransientRanges::Key;
    const auto key = [](ResultQuantity quantity, ShellSide side) {
        return Key{.quantity = quantity, .averaging = c::Averaging::Nodal, .side = side};
    };
    const Key top = key(ResultQuantity::Sxx, ShellSide::Top);
    const Key bottom = key(ResultQuantity::Sxx, ShellSide::Bottom);
    REQUIRE(ranges.find(std::array{top, bottom}));
    const auto of = [&](const Key& k) { return ranges.range(k).value_or(std::pair{0.0, 0.0}); };
    CHECK(std::abs(of(top).second - 2.0 * kSurface) < 1e-9);
    CHECK(std::abs(of(bottom).first + 2.0 * kSurface) < 1e-9);
    // A force is the same at every side: nothing more to look for.
    REQUIRE(ranges.find(std::array{key(ResultQuantity::Mxx, ShellSide::Top)}));
    const int passes = ranges.passes();
    REQUIRE(ranges.find(std::array{key(ResultQuantity::Mxx, ShellSide::Bottom)}));
    CHECK(ranges.passes() == passes);
}

TEST_CASE("REQ-035-08, 12: the shells of a mode of vibration", "[app][shell][shell_results][modal]")
{
    const c::StaticResult solved = shellResult();
    c::ModalResult modal;
    modal.modes.resize(1);
    modal.modes[0].displacements = solved.displacements;
    modal.modes[0].rotations = solved.rotations;
    modal.roles.assign(3, c::ElementRole::Shell);
    modal.roles[static_cast<std::size_t>(indexOf(*solved.mesh, 3))] = c::ElementRole::None;
    s::AnalysisResult result;
    result.settings.type = s::AnalysisType::Modal;
    result.mesh = solved.mesh;
    result.data = std::move(modal);
    CHECK_FALSE(std::ranges::any_of(fem::app::quantitiesOf(result),
                                    [](ResultQuantity q) { return c::isPlaneQuantity(q); }));
    const auto prepared =
        fem::app::prepareResult(shared(std::move(result)), 0, ResultQuantity::UMagnitude);
    REQUIRE(prepared->planeScene);
    CHECK(prepared->planeScene->corners().count() == 8);
    REQUIRE(prepared->planeValues);
    CHECK(std::ranges::all_of(*prepared->planeValues,
                              [](float v) { return std::abs(v - 0.01F) < 1e-6F; }));
}
