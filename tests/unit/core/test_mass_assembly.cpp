// Feature 032, T01 (REQ-032-03, 07 to 10; NFR-032-04): the mass of the truss,
// the assembly of the mass matrix, the checks of the densities, and the mass
// and the centre of mass of a model.

#include "bar_meshes.hpp"
#include "beam_models.hpp"
#include "detail/static_stages.hpp"

#include <fem/core/mass_matrix.hpp>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>

#include <Eigen/Core>
#include <atomic>
#include <cmath>
#include <cstddef>
#include <optional>
#include <string>
#include <vector>

using Catch::Approx;
using fem::core::DofType;
using fem::core::ElementIds;
using fem::core::ElementKind;
using fem::core::ExternalId;
using fem::core::MassKind;
using fem::core::Model;
using fem::core::NodeIds;
using fem::core::detail::StaticProblem;
using fem::core::test::TrussSpec;

namespace {

constexpr double kDensity = 7.85e-9;
constexpr double kArea = 150.0;

Model barsModel(const TrussSpec& spec, ElementKind kind, std::optional<double> density = kDensity)
{
    Model model;
    model.mesh = fem::core::test::trussMesh(spec);
    model.materials.push_back(
        {.name = "Steel", .youngsModulus = 210e3, .poissonsRatio = 0.3, .density = density});
    model.sections.push_back({.name = "Bar", .area = kArea});
    ElementIds bars;
    for (std::size_t j = 0; j < spec.bars.size(); ++j) {
        bars.ids.push_back(static_cast<ExternalId>(j) + 1);
    }
    model.assignments.push_back(
        {.elements = bars, .kind = kind, .material = "Steel", .section = "Bar"});
    return model;
}

// A tetrahedron of bars.
TrussSpec tetrahedron()
{
    return {.nodes = {{0, 0, 0}, {3, 0, 0}, {0, 4, 0}, {0, 0, 5}},
            .bars = {{0, 1}, {0, 2}, {0, 3}, {1, 2}, {1, 3}, {2, 3}}};
}

double totalLength(const TrussSpec& spec)
{
    double sum = 0.0;
    for (const auto& bar : spec.bars) {
        sum += (spec.nodes[static_cast<std::size_t>(bar[1])] -
                spec.nodes[static_cast<std::size_t>(bar[0])])
                   .norm();
    }
    return sum;
}

} // namespace

TEST_CASE("REQ-032-03: the mass of a truss acts in every direction", "[core][mass]")
{
    const TrussSpec spec{.nodes = {{0, 0, 0}, {3, 4, 0}}, .bars = {{0, 1}}};
    const auto kind = GENERATE(ElementKind::Truss2D, ElementKind::Truss3D);
    const Model model = barsModel(spec, kind);
    const auto problem = StaticProblem::prepare(model, {}, false);
    REQUIRE(problem.has_value());
    const Eigen::Index dims = kind == ElementKind::Truss2D ? 2 : 3;
    const double m = kDensity * kArea * 5.0;

    const auto consistent = (*problem)->assembleMass(MassKind::Consistent);
    REQUIRE(consistent.has_value());
    Eigen::MatrixXd expected = Eigen::MatrixXd::Zero(2 * dims, 2 * dims);
    for (Eigen::Index i = 0; i < dims; ++i) {
        expected(i, i) = expected(dims + i, dims + i) = m / 3.0;
        expected(dims + i, i) = m / 6.0; // the lower triangle
    }
    CHECK(Eigen::MatrixXd(*consistent).isApprox(expected, 1e-14));

    const auto lumped = (*problem)->assembleMass(MassKind::Lumped);
    REQUIRE(lumped.has_value());
    CHECK(lumped->nonZeros() == 2 * dims); // diagonal, and stored so
    const Eigen::MatrixXd half = Eigen::MatrixXd::Identity(2 * dims, 2 * dims) * (m / 2.0);
    CHECK(Eigen::MatrixXd(*lumped).isApprox(half, 1e-14));
}

TEST_CASE("REQ-032-08: the mass takes the free dofs of the stiffness", "[core][mass]")
{
    Model model = barsModel(tetrahedron(), ElementKind::Truss3D);
    for (const DofType dof : {DofType::U, DofType::V, DofType::W}) {
        model.restraints.push_back({.nodes = NodeIds{{1, 2, 3}}, .dof = dof, .value = 0.0});
    }
    const auto problem = StaticProblem::prepare(model, {}, false);
    REQUIRE(problem.has_value());
    const auto stiffness = (*problem)->assemble();
    REQUIRE(stiffness.has_value());
    for (const MassKind kind : {MassKind::Consistent, MassKind::Lumped}) {
        const auto mass = (*problem)->assembleMass(kind);
        REQUIRE(mass.has_value());
        CHECK(mass->rows() == stiffness->matrix.rows());
        CHECK(mass->rows() == 3);
        CHECK(mass->isCompressed());
    }
}

TEST_CASE("NFR-032-04: the mass is the same with any number of threads", "[core][mass]")
{
    const Model model = barsModel(tetrahedron(), ElementKind::Truss3D);
    const auto one = StaticProblem::prepare(model, {.threads = 1}, false);
    const auto many = StaticProblem::prepare(model, {.threads = 4}, false);
    REQUIRE(one.has_value());
    REQUIRE(many.has_value());
    const auto a = (*one)->assembleMass(MassKind::Consistent);
    const auto b = (*many)->assembleMass(MassKind::Consistent);
    REQUIRE(a.has_value());
    REQUIRE(b.has_value());
    CHECK(Eigen::MatrixXd(*a).isApprox(Eigen::MatrixXd(*b), 1e-15));
    CHECK(fem::core::massSummary(model, 1)->mass == fem::core::massSummary(model, 4)->mass);
}

TEST_CASE("REQ-032-08: the assembly of the mass is cancelled", "[core][mass]")
{
    const Model model = barsModel(tetrahedron(), ElementKind::Truss3D);
    const std::atomic<bool> cancel{true};
    const auto problem = StaticProblem::prepare(model, {.control = {.cancel = &cancel}}, false);
    REQUIRE(problem.has_value());
    const auto mass = (*problem)->assembleMass(MassKind::Consistent);
    REQUIRE_FALSE(mass.has_value());
    CHECK(mass.error().cancelled);
}

TEST_CASE("REQ-032-09: a missing density and a model without mass are refused", "[core][mass]")
{
    const auto missing =
        fem::core::massSummary(barsModel(tetrahedron(), ElementKind::Truss3D, std::nullopt));
    REQUIRE_FALSE(missing.has_value());
    CHECK(missing.error().message.find("Steel") != std::string::npos);
    CHECK(missing.error().message.find("density") != std::string::npos);

    const auto zero = fem::core::massSummary(barsModel(tetrahedron(), ElementKind::Truss3D, 0.0));
    REQUIRE_FALSE(zero.has_value());
    CHECK(zero.error().message.find("no mass") != std::string::npos);

    // Zero, given, is accepted beside a material with mass; a material that
    // no element uses does not matter.
    Model mixed = barsModel(tetrahedron(), ElementKind::Truss3D);
    mixed.materials.push_back(
        {.name = "Light", .youngsModulus = 210e3, .poissonsRatio = 0.3, .density = 0.0});
    mixed.materials.push_back({.name = "Unused", .youngsModulus = 210e3, .poissonsRatio = 0.3});
    mixed.assignments.front().elements = ElementIds{{1}};
    mixed.assignments.push_back({.elements = ElementIds{{2, 3, 4, 5, 6}},
                                 .kind = ElementKind::Truss3D,
                                 .material = "Light",
                                 .section = "Bar"});
    const auto light = fem::core::massSummary(mixed);
    REQUIRE(light.has_value());
    CHECK(light->mass == Approx(kDensity * kArea * 3.0).epsilon(1e-13));
}

TEST_CASE("REQ-032-10: the mass and the centre of mass of a model", "[core][mass]")
{
    // Moved away from the origin; supports do not take mass away.
    const Eigen::Vector3d shift(100.0, -50.0, 20.0);
    TrussSpec spec = tetrahedron();
    Eigen::Vector3d first = Eigen::Vector3d::Zero();
    for (auto& node : spec.nodes) {
        node += shift;
    }
    for (const auto& bar : spec.bars) {
        const Eigen::Vector3d a = spec.nodes[static_cast<std::size_t>(bar[0])];
        const Eigen::Vector3d b = spec.nodes[static_cast<std::size_t>(bar[1])];
        first += (b - a).norm() * (a + b) / 2.0;
    }
    Model model = barsModel(spec, ElementKind::Truss3D);
    model.restraints.push_back({.nodes = NodeIds{{1}}, .dof = DofType::U, .value = 0.0});
    const auto summary = fem::core::massSummary(model);
    REQUIRE(summary.has_value());
    const double length = totalLength(spec);
    CHECK(summary->mass == Approx(kDensity * kArea * length).epsilon(1e-13));
    CHECK(summary->centre.isApprox(first / length, 1e-12));

    // In the plane.
    const TrussSpec flat{.nodes = {{1, 2, 0}, {5, 2, 0}, {5, 8, 0}}, .bars = {{0, 1}, {1, 2}}};
    const auto plane = fem::core::massSummary(barsModel(flat, ElementKind::Truss2D));
    REQUIRE(plane.has_value());
    CHECK(plane->centre.isApprox(Eigen::Vector3d(42.0 / 10.0, 38.0 / 10.0, 0.0), 1e-12));
}

TEST_CASE("REQ-032-10: the mass of beams on a foundation", "[core][mass]")
{
    // The field of a beam with warping bends on its foundation (beta L = 3);
    // the mass of the model does not depend on it, nor on a release that
    // only the foundation holds.
    namespace t = fem::core::test;
    const TrussSpec spec{.nodes = {{1, 0, 0}, {5, 0, 0}, {9, 3, 0}}, .bars = {{0, 1}, {1, 2}}};
    Model model = t::beamModel(spec, ElementKind::Beam3D);
    model.sections.front().warpingConstant = 1e-7;
    model.assignments.front().warping = true;
    const auto reference = fem::core::massSummary(model);
    REQUIRE(reference.has_value());
    CHECK(reference->mass == Approx(7850.0 * t::kArea * 9.0).epsilon(1e-10));
    const double k = 4.0 * t::kE * t::kIy * std::pow(3.0 / 4.0, 4);
    model.foundations.push_back({.elements = model.assignments.front().elements,
                                 .translational = Eigen::Vector3d(0.0, k, k),
                                 .torsional = 1e4});
    fem::core::EndConnection twist{.elements = ElementIds{{1}}, .end = fem::core::BarEnd::Both};
    twist.stiffness[3] = 0.0;
    model.endConnections.push_back(twist);
    const auto summary = fem::core::massSummary(model);
    if (!summary) {
        INFO(summary.error().message);
        REQUIRE(summary.has_value());
    }
    CHECK(summary->mass == Approx(reference->mass).epsilon(1e-10));
    CHECK(summary->centre.isApprox(reference->centre, 1e-10));
}
